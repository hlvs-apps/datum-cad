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
//! A unit's value is its OUTPUT — the exact bytes it wrote to stdout and stderr — and its
//! verdict (the exit code / the status). It is recorded while the unit runs: the process's
//! stdout / stderr file descriptors are redirected into pipes for the unit's duration and
//! copied on to the real destinations as they arrive (the live output is unchanged),
//! [`capture`]. How depends on where the two streams go ([`Streams`], probed once, part of
//! the key):
//!
//! - ONE destination (a terminal, `2>&1`, one pipe): descriptors 1 and 2 point at ONE pipe,
//!   so the bytes are recorded in the very order the program wrote them — what the
//!   destination shows, scheduling-independent — and replayed to stdout, the same
//!   destination. Stored only while no profile switch is set ([`storable`]: a profile line
//!   another thread prints could split a report line in the one stream);
//! - two destinations (`> out 2> err`): a pipe per stream, each recorded byte-exact (their
//!   relative order reaches no single destination);
//! - neither provable (one file through two descriptions with their own positions, two
//!   terminals that may be one): nothing is cached.
//!
//! `[assembly-profile]` / `[export-profile]` lines (timings, never part of the report) and the
//! gate cache's notes on its own state ([`CACHE_NOTES`]: `note: motion verdict reused from
//! cache …`, printed by a ride's threading circulation) are shown, never stored. On a hit the
//! bytes are written back and the verdict returned: stdout, stderr without profile lines and
//! the exit code are those of a fresh run with the cache off, byte for byte — the combined
//! output of `2>&1` too (`crates/datum-cli/tests/cli_verdict_cache.rs`).
//!
//! A unit is stored only when its output was captured WHOLE. When the capture cannot start
//! (no descriptor, pipe or thread left; another thread capturing), a unit printed live runs
//! uncaptured and is not stored, and a SILENT unit (the [`Prefill`]) does not run at all — it
//! would print. A reader that fails, or a real destination that closes (`datum … | head`),
//! stores nothing; the closed destination also closes the pipe, so the unit's next write
//! fails as it would without the capture, and output that never reached its destination
//! (a full disk) fails the command even when the unit had finished writing. A panic in a unit
//! is resumed once the descriptors are back (a silent unit's stderr — the message — is shown
//! first). A fatal ABORT while a unit is captured (a stack overflow, out of memory, a C++
//! `std::terminate`) ends the readers too: the last lines they had not copied yet, the abort
//! message among them, can be lost — rerun with `DATUM_GATE_CACHE=off` to see them.
//!
//! ## The trust model (the gate cache's)
//!
//! An entry is reused only when EVERYTHING the unit reads is equal. The key material — stored
//! in full in the entry and compared byte for byte on load — holds:
//!
//! - the cache format, the datum version and [`crate::gate_cache::SOURCE_HASH`] (every
//!   compiler source, the kernel shim, the CLI, the dependency lock and manifests: any code or
//!   dependency change misses), the build (debug / release, architecture, OS, the `occt`
//!   feature), the OpenCascade version and how the output is recorded ([`Streams`]);
//! - the exact IR: SHA-256 of the design's `Debug` rendering plus every field it omits
//!   (the manufacturing record, the member-name tables, the view flags), and the content of
//!   every imported asset ([`asset_digest`]: read through the import's guard; nothing is
//!   cached in a run whose STEP asset names other files, which the kernel's import reads too,
//!   and no unit is stored once an asset's file changed since: [`changed_asset`]);
//! - the SOURCE MAP (every file's path and text: diagnostics are rendered from it);
//! - the unit's own inputs (`Debug`, exact: floats print their shortest round-trip form):
//!   the deliverable's root and name, its joint rows and the gate's insertion orders, the
//!   force / FEM status, the root's index and whether several roots are reported;
//! - every switch a check reads — [`crate::gate_cache::SWITCHES`] (`DATUM_JOINT_KERNEL`,
//!   `DATUM_JOINT_MEMO`, `DATUM_INSERTION_EXHAUSTIVE`, `DATUM_GEOM_MEMO`,
//!   `DATUM_MESH_COLLISION`, `DATUM_LOWERING_MEMO`, `DATUM_GEOM_CACHE`,
//!   `DATUM_PARALLEL_LOWERING`, `DATUM_SHARED_MESHES`): a memo, cache or parallel path
//!   switched off is never defeated by an entry stored with it on.
//!
//! NOT part of the key, because they provably change no printed byte and no verdict:
//! `DATUM_CONCURRENT_PHASES` and `DATUM_ASSEMBLY_LANES` (scheduling: `cli_every_design.rs`
//! compares the modes),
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
//! the way to measure the checks themselves (a profile of a hit has no check lines). A DEBUG
//! build caches only in a directory `DATUM_GATE_CACHE` names (the CLI tests never fill the
//! user's default cache).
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
pub(crate) const FORMAT: u32 = 2;

/// The first bytes of every entry (eviction deletes no `.verdict` file without them).
pub(crate) const MAGIC: &[u8] = b"datum-verdict\n";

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

/// The switches that print profile lines ([`PROFILE_PREFIXES`]).
const PROFILE_SWITCHES: [&str; 2] = ["DATUM_ASSEMBLY_PROFILE", "DATUM_EXPORT_PROFILE"];

/// The prefixes of the gate cache's notes about ITS state in this run (`note: motion verdict
/// reused from cache (key …)`, a failed store): a unit that prints one (the threading
/// circulation of a ride, inside a deliverable's report) shows it live but never stores it —
/// a replay is the report of a run that consulted no cache, as with `DATUM_GATE_CACHE=off`.
const CACHE_NOTES: [&[u8]; 4] = [
    b"note: motion verdict reused from cache",
    b"note: the motion verdict could not be cached",
    b"note: gate verdict reused from cache",
    b"note: the gate verdict could not be cached",
];

/// The cache, when units are cached in this run: the gate cache's directory
/// (`DATUM_GATE_CACHE`), no trace switch set, and output capture available ([`streams`]). A
/// DEBUG build caches only in a directory named explicitly: the CLI tests (debug builds that
/// leave the switch unset) never fill the user's default cache.
fn cache() -> Option<GateCache> {
    if cfg!(test) || !cfg!(unix) {
        // The CLI's own unit tests share one process (and its stdout / stderr) between
        // threads; the CLI tests run the binary.
        return None;
    }
    if BYPASS.iter().any(|v| std::env::var_os(v).is_some()) {
        return None;
    }
    if cfg!(debug_assertions) && std::env::var_os("DATUM_GATE_CACHE").is_none() {
        return None;
    }
    streams()?;
    GateCache::from_env()
}

/// Where this process's stdout and stderr go: it decides how a unit's output is recorded, and
/// it is part of every key (an entry is replayed only to the same kind of destination).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Streams {
    /// Two different destinations (`> out 2> err`, two pipes): each stream is recorded on its
    /// own pipe, byte-exact. Their relative order reaches no single destination, so it is not
    /// kept (the two pipes are read by two threads).
    Separate,
    /// ONE destination (a terminal, `2>&1`, one pipe): while a unit runs, descriptors 1 and 2
    /// point at ONE pipe, so its bytes are recorded in the very order the program wrote them
    /// (what the destination shows) and replayed to stdout — the same destination.
    Merged,
}

impl Streams {
    fn name(self) -> &'static str {
        match self {
            Streams::Separate => "separate",
            Streams::Merged => "merged",
        }
    }
}

/// This process's [`Streams`], probed once; `None` when they cannot be told apart exactly (a
/// descriptor that cannot be inspected, one file written through two descriptions that keep
/// their own positions, two terminals that may be one): nothing is cached then.
fn streams() -> Option<Streams> {
    static STREAMS: std::sync::OnceLock<Option<Streams>> = std::sync::OnceLock::new();
    *STREAMS.get_or_init(|| {
        #[cfg(unix)]
        {
            fd::probe()
        }
        #[cfg(not(unix))]
        {
            None
        }
    })
}

/// Whether what a unit prints in this run can be STORED (a stored entry is replayed whatever
/// this says): with separate streams always; with merged ones only while no profile switch
/// is set — a profile line other threads print could split a report line in the one merged
/// stream, where the two could no longer be told apart.
fn storable() -> bool {
    match streams() {
        Some(Streams::Separate) => true,
        Some(Streams::Merged) => PROFILE_SWITCHES
            .iter()
            .all(|v| std::env::var_os(v).is_none()),
        None => false,
    }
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
    /// Each imported asset's file as it was fingerprinted ([`FileStamp`]): a unit is not
    /// stored when one changed since ([`Unit::store`]).
    stamps: Vec<(String, FileStamp)>,
    source: String,
}

impl Digest {
    /// The digests of `design` and `source`; `None` when nothing is cached in this run (the
    /// cache is off, so a run without a cache pays nothing, or an imported asset cannot be
    /// fingerprinted whole: [`asset_digest`]).
    pub(crate) fn of(design: &Design, source: &SourceMap) -> Option<Digest> {
        cache()?;
        let t0 = datum_core::profile::Stamp::now();
        let mut assets = Vec::with_capacity(design.imported_assets.len());
        let mut stamps = Vec::with_capacity(design.imported_assets.len());
        for a in &design.imported_assets {
            match asset_digest(a) {
                Ok((content, stamp)) => {
                    assets.push((a.path.clone(), content));
                    stamps.push((a.path.clone(), stamp));
                }
                Err(why) => {
                    profile(format_args!(
                        "off for this run: the imported `{}` {why}",
                        a.path
                    ));
                    return None;
                }
            }
        }
        let digest = Digest {
            design: design_sha(design),
            assets,
            stamps,
            source: debug_sha(source),
        };
        datum_core::ride_assembly::note("verdict cache: the key digests", t0);
        Some(digest)
    }
}

/// The content digest of an imported asset, read through the import's own guard (`datum_core`'s
/// build-time asset gate): a regular file (a FIFO or a device is never opened: the read could
/// block), inside the project root the loader recorded (a symlink swapped in since cannot
/// point the read elsewhere). `Err` (why) when the asset cannot be fingerprinted WHOLE: the
/// guard refuses it, it cannot be read, it changed while it was read, or it is a STEP file
/// that names other files ([`names_other_files`]: the kernel's import reads those too, and no
/// key holds their bytes). With the digest, the file's [`FileStamp`] from before the read.
fn asset_digest(asset: &datum_core::ir::ImportedAsset) -> Result<(String, FileStamp), String> {
    let path = std::path::Path::new(&asset.path);
    let meta = std::fs::metadata(path).map_err(|e| format!("cannot be read: {e}"))?;
    if !meta.is_file() {
        return Err("is not a regular file".into());
    }
    let stamp = FileStamp::of(&meta);
    if let Some(root) = &asset.root {
        let real = std::fs::canonicalize(path).map_err(|e| format!("cannot be resolved: {e}"))?;
        if datum_core::module::asset_escapes_root(std::path::Path::new(root), &real) {
            return Err("resolves outside the project root".into());
        }
    }
    let bytes = std::fs::read(path).map_err(|e| format!("cannot be read: {e}"))?;
    if FileStamp::now(path).as_ref() != Some(&stamp) {
        return Err("changed while it was read".into());
    }
    if asset.format == datum_core::ir::AssetFormat::Step && names_other_files(&bytes) {
        return Err("references other files (STEP external references)".into());
    }
    Ok((sha_hex(&bytes), stamp))
}

/// What an imported asset's file looked like: its size, its modification time and (unix)
/// its device, inode and status-change time. A file replaced (renamed over) or rewritten
/// since differs — the run's geometry may then have read other bytes than its key holds.
#[derive(Clone, Debug, PartialEq)]
struct FileStamp {
    len: u64,
    modified: Option<std::time::SystemTime>,
    #[cfg(unix)]
    node: (u64, u64, i64, i64),
}

impl FileStamp {
    fn of(meta: &std::fs::Metadata) -> FileStamp {
        #[cfg(unix)]
        use std::os::unix::fs::MetadataExt as _;
        FileStamp {
            len: meta.len(),
            modified: meta.modified().ok(),
            #[cfg(unix)]
            node: (meta.dev(), meta.ino(), meta.ctime(), meta.ctime_nsec()),
        }
    }

    /// The stamp of `path` now; `None` when it cannot be read.
    fn now(path: &std::path::Path) -> Option<FileStamp> {
        std::fs::metadata(path).ok().map(|m| FileStamp::of(&m))
    }
}

/// The first asset of `stamps` whose file is no longer as it was fingerprinted.
fn changed_asset(stamps: &[(String, FileStamp)]) -> Option<&str> {
    stamps
        .iter()
        .find(|(path, stamp)| FileStamp::now(std::path::Path::new(path)).as_ref() != Some(stamp))
        .map(|(path, _)| path.as_str())
}

/// The STEP entity keywords through which OpenCASCADE's STEP reader loads ANOTHER file
/// (OCCT 7.9, `STEPConstruct_ExternRefs::LoadExternRefs`, followed by
/// `STEPCAFControl_Reader::Transfer`; the plain `STEPControl_Reader` follows none). Every
/// external reference it resolves goes through an entity of one of two types:
///
/// - `StepBasic_DocumentFile` — `DOCUMENT_FILE`, AP214 short name `DCMFL` — the file an
///   `APPLIED_DOCUMENT_REFERENCE` names (directly, or through the product definition below);
///   the type has no subtypes;
/// - `StepBasic_ProductDefinitionWithAssociatedDocuments` —
///   `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS`, short name `PDWAD` — whose documents'
///   names are file names (any `DOCUMENT`, not only a `DOCUMENT_FILE`).
///
/// The reader knows an entity only by its keyword (`RWStepAP214_ReadWriteModule::CaseStep`,
/// long or short name, no complex instance maps to either type), and its lexer takes a keyword
/// as one unbroken run of letters, digits and `_` — so a file that loads another holds one of
/// these words verbatim. OCCT 7.9 matches keywords case-sensitively (a lowercase spelling loads
/// nothing); the scan still ignores case, so a reader that folds it cannot slip past.
const FILE_REFERENCE_KEYWORDS: [&[u8]; 4] = [
    b"DOCUMENT_FILE",
    b"DCMFL",
    b"PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS",
    b"PDWAD",
];

/// Whether STEP `bytes` may load another file: they hold one of the
/// [`FILE_REFERENCE_KEYWORDS`] in any case, anywhere in the file (a match in a name, a string
/// or a comment only turns the cache off for the run). One pass over the bytes: only a `D` or
/// a `P` is compared further.
fn names_other_files(bytes: &[u8]) -> bool {
    bytes.iter().enumerate().any(|(i, b)| {
        let first = b.to_ascii_uppercase();
        (first == b'D' || first == b'P')
            && FILE_REFERENCE_KEYWORDS.iter().any(|k| {
                k[0] == first
                    && bytes
                        .get(i..i + k.len())
                        .is_some_and(|w| w.eq_ignore_ascii_case(k))
            })
    })
}

/// The key material of a unit (one JSON object, canonical: every field a string or a list);
/// `None` if it cannot be serialized (the unit is then not cached — never an empty key two
/// units could share).
fn material(kind: &str, digest: &Digest, inputs: &dyn std::fmt::Debug) -> Option<String> {
    #[derive(serde::Serialize)]
    struct Material<'a> {
        format: u32,
        kind: &'a str,
        datum_version: &'a str,
        source_hash: &'a str,
        build: String,
        kernel_version: String,
        streams: &'a str,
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
        // The build, its features included: a build without OpenCascade and one with the
        // kernel switched off (`DATUM_JOINT_KERNEL=off`) both report the kernel `stub`.
        build: format!(
            "{} {} {} occt={}",
            if cfg!(debug_assertions) {
                "debug"
            } else {
                "release"
            },
            std::env::consts::ARCH,
            std::env::consts::OS,
            cfg!(feature = "occt")
        ),
        kernel_version: crate::kernel_version(),
        // How the output was recorded: an entry is replayed only to the same kind of
        // destination ([`Streams`]).
        streams: streams().map_or("unknown", Streams::name),
        design_sha256: &digest.design,
        assets: &digest.assets,
        source_sha256: &digest.source,
        inputs_sha256: debug_sha(inputs),
        switches: crate::gate_cache::SWITCHES
            .iter()
            .map(|v| (*v, std::env::var(v).ok()))
            .collect(),
    };
    serde_json::to_string(&m).ok()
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
    run(unit.as_ref(), || {
        crate::laser::verify(design, roots, source)
    })
}

/// Standard output.
const STDOUT: u8 = 1;
/// Standard error.
const STDERR: u8 = 2;

/// What a unit printed: its chunks in the order they arrived, each on its stream
/// ([`STDOUT`] / [`STDERR`]; with [`Streams::Merged`] both streams are ONE, recorded and
/// replayed as [`STDOUT`]), profile lines and [`CACHE_NOTES`] left out.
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

    /// Print it again, chunk by chunk, through the process's stdout / stderr — as the unit
    /// printed it: a write that fails (a closed pipe: `datum … | head`) panics with the
    /// message `print!` / `eprint!` give, as the unit's own write would have.
    fn replay(&self) {
        self.write(None, |stream, e| {
            let name = if stream == STDOUT { "stdout" } else { "stderr" };
            panic!("failed printing to {name}: {e}")
        });
    }

    /// After a SILENT unit panicked: show what it printed on stderr (the panic message among
    /// it) — everything, when the streams were merged (one destination, no streams to tell).
    /// Best effort: the panic is resumed next.
    fn show_after_panic(&self) {
        let only = (streams() != Some(Streams::Merged)).then_some(STDERR);
        self.write(only, |_, _| ());
    }

    /// Write the chunks (of stream `only`, when given) to stdout / stderr; `failed` is told of
    /// a write that fails (the rest is still tried).
    fn write(&self, only: Option<u8>, failed: impl Fn(u8, std::io::Error)) {
        use std::io::Write;
        let flush = |failed: &dyn Fn(u8, std::io::Error)| {
            if let Err(e) = std::io::stdout().lock().flush() {
                failed(STDOUT, e);
            }
        };
        for (stream, bytes) in &self.chunks {
            if only.is_some_and(|s| s != *stream) {
                continue;
            }
            let written = if *stream == STDOUT {
                std::io::stdout().lock().write_all(bytes)
            } else {
                flush(&failed);
                std::io::stderr().lock().write_all(bytes)
            };
            if let Err(e) = written {
                failed(*stream, e);
            }
        }
        flush(&failed);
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
    /// The imported assets as they were fingerprinted ([`Digest::stamps`]).
    stamps: Vec<(String, FileStamp)>,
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
        let material = material(kind, digest, inputs)?;
        Some(Unit {
            cache,
            hex: sha_hex(material.as_bytes()),
            material,
            stamps: digest.stamps.clone(),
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

    /// Store `transcript` and `outcome` (best effort: a failure is a profile line) — not
    /// when an imported asset changed since it was fingerprinted ([`changed_asset`]): the
    /// verdict may hold another revision's geometry than its key names.
    fn store<T: Outcome>(&self, transcript: &Transcript, outcome: &T) {
        if let Some(path) = changed_asset(&self.stamps) {
            profile(format_args!(
                "{} not stored: the imported `{path}` changed during the run",
                self.what
            ));
            return;
        }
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

    /// The profile line of a unit this run cannot store ([`storable`]).
    fn not_storable(&self) {
        profile(format_args!(
            "{} not stored: stdout and stderr share one destination while profiling",
            self.what
        ));
    }

    /// Run `unit` — printed live — and store what it printed and returned (when it could be
    /// recorded whole: [`capture`]).
    pub(crate) fn record<T: Outcome>(&self, unit: impl FnOnce() -> T) -> T {
        let (outcome, transcript) = capture(unit);
        match transcript {
            Some(transcript) => self.store(&transcript, &outcome),
            None if !storable() => self.not_storable(),
            None => profile(format_args!(
                "{} not stored: its output could not be recorded whole",
                self.what
            )),
        }
        outcome
    }

    /// Run `unit` SILENTLY (what it prints is stored, never shown; its profile lines are
    /// shown) and store what it printed and returned. When its output cannot be captured,
    /// `unit` does NOT run (it would print): nothing is stored, nothing printed.
    pub(crate) fn record_silently<T: Outcome>(&self, unit: impl FnOnce() -> T) {
        match capture_silently(unit) {
            Some((outcome, Some(transcript))) => self.store(&transcript, &outcome),
            Some((_, None)) => profile(format_args!(
                "{} not stored: its output could not be recorded whole",
                self.what
            )),
            None if !storable() => self.not_storable(),
            None => profile(format_args!(
                "{} not recorded: its output could not be captured",
                self.what
            )),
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

/// Run `unit` with this process's stdout and stderr recorded while still printed live, as
/// they arrive. The transcript is `None` when it cannot be stored: the output is not storable
/// in this run ([`storable`]), could not be captured (no pipe or thread, another thread
/// capturing, not Unix: `unit` then ran with the output as it was), or not WHOLE (a reader
/// failed, the real destination closed). A panic in `unit` is resumed once the descriptors
/// are back. Output that did not reach its real destination (a full disk, a closed pipe:
/// `datum … | head`) panics with the message `print!` / `eprint!` give, as the unit's own
/// write would have — even when the unit had already written it all into the pipe, so the
/// command never succeeds with its report lost.
pub(crate) fn capture<T>(unit: impl FnOnce() -> T) -> (T, Option<Transcript>) {
    #[cfg(unix)]
    {
        let Some(active) = streams()
            .filter(|_| storable())
            .and_then(|s| fd::Active::start(true, s))
        else {
            return (unit(), None);
        };
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(unit));
        let (transcript, whole, lost) = active.finish();
        match result {
            Ok(out) => {
                if let Some((stream, e)) = lost {
                    let name = if stream == STDOUT { "stdout" } else { "stderr" };
                    panic!("failed printing to {name}: {e}")
                }
                (out, whole.then_some(transcript))
            }
            Err(panic) => std::panic::resume_unwind(panic),
        }
    }
    #[cfg(not(unix))]
    {
        (unit(), None)
    }
}

/// Run `unit` SILENTLY with its output recorded: `None` — and `unit` NOT run — when the
/// output cannot be captured storably, so a silent unit never prints. Else `unit`'s value and
/// its transcript (`None` when not whole). A panic in `unit` shows what it printed on stderr
/// (the message), then is resumed.
fn capture_silently<T>(unit: impl FnOnce() -> T) -> Option<(T, Option<Transcript>)> {
    #[cfg(unix)]
    {
        let active = fd::Active::start(false, streams().filter(|_| storable())?)?;
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(unit));
        // Silent: nothing is copied to a real destination, so nothing is lost there.
        let (transcript, whole, _) = active.finish();
        match result {
            Ok(out) => Some((out, whole.then_some(transcript))),
            Err(panic) => {
                transcript.show_after_panic();
                std::panic::resume_unwind(panic)
            }
        }
    }
    #[cfg(not(unix))]
    {
        let _ = unit;
        None
    }
}

/// How the line being recorded on a filtered stream (stderr; the one merged stream) is
/// treated — decided by its first bytes.
#[derive(Debug)]
enum Line {
    /// Undecided: the bytes so far could still begin a profile line or a cache note — held
    /// back until they cannot.
    Held(Vec<u8>),
    /// Report output: recorded as it arrives.
    Report,
    /// A profile line: shown (forwarded when not teeing), never stored.
    Profile,
    /// A note on the cache's state ([`CACHE_NOTES`]): shown only when teeing, never stored.
    Note,
}

impl Default for Line {
    fn default() -> Line {
        Line::Held(Vec::new())
    }
}

/// The recorder of one capture: stdout as it comes; stderr (or the one merged stream) line by
/// line, a profile line or a cache note left out — and a profile line, when not teeing, still
/// shown. Bytes are recorded as they arrive, except the first bytes of a line while they may
/// still begin a line left out.
#[derive(Debug, Default)]
struct Recorder {
    transcript: Transcript,
    /// ONE stream carries stdout and stderr ([`Streams::Merged`], fed as [`STDOUT`]).
    merged: bool,
    /// The line being written on the filtered stream.
    line: Line,
    /// A profile line arrived on the merged stream: other threads may have split a report
    /// line with it there, so the transcript is not trusted.
    poisoned: bool,
}

impl Recorder {
    fn new(merged: bool) -> Recorder {
        Recorder {
            merged,
            ..Recorder::default()
        }
    }

    /// The stream id the filtered stream is recorded as.
    fn filtered(&self) -> u8 {
        if self.merged {
            STDOUT
        } else {
            STDERR
        }
    }

    /// Record `bytes` of `stream`; `forward` receives the profile lines (silent mode).
    fn feed(&mut self, stream: u8, bytes: &[u8], forward: &mut dyn FnMut(&[u8])) {
        if !self.merged && stream == STDOUT {
            self.transcript.push(STDOUT, bytes);
            return;
        }
        let mut rest = bytes;
        while !rest.is_empty() {
            let end = rest
                .iter()
                .position(|&b| b == b'\n')
                .map_or(rest.len(), |at| at + 1);
            let (segment, tail) = rest.split_at(end);
            rest = tail;
            self.segment(segment, forward);
            if segment.ends_with(b"\n") {
                self.end_line();
            }
        }
    }

    /// The next bytes of the current line (up to and including its newline).
    fn segment(&mut self, bytes: &[u8], forward: &mut dyn FnMut(&[u8])) {
        let stream = self.filtered();
        match &mut self.line {
            Line::Report => self.transcript.push(stream, bytes),
            Line::Profile => forward(bytes),
            Line::Note => {}
            Line::Held(held) => {
                held.extend_from_slice(bytes);
                let starts = |prefixes: &[&[u8]]| prefixes.iter().any(|p| held.starts_with(p));
                if starts(&PROFILE_PREFIXES) {
                    forward(held);
                    self.poisoned |= self.merged;
                    self.line = Line::Profile;
                } else if starts(&CACHE_NOTES) {
                    self.line = Line::Note;
                } else if !PROFILE_PREFIXES
                    .iter()
                    .chain(&CACHE_NOTES)
                    .any(|p| p.starts_with(held))
                {
                    let held = std::mem::take(held);
                    self.transcript.push(stream, &held);
                    self.line = Line::Report;
                }
            }
        }
    }

    /// A newline ended the current line: bytes still held began no line left out.
    fn end_line(&mut self) {
        if let Line::Held(held) = std::mem::take(&mut self.line) {
            let stream = self.filtered();
            self.transcript.push(stream, &held);
        }
    }

    /// The transcript (the unfinished last line included) and whether it can be trusted.
    fn finish(mut self) -> (Transcript, bool) {
        self.end_line();
        (self.transcript, !self.poisoned)
    }
}

#[cfg(unix)]
mod fd {
    //! The capture itself: file descriptors 1 and 2 pointed at pipes (one per stream, or ONE
    //! for both: [`Streams`]), a reader thread per pipe.

    use std::io::Write;
    use std::os::fd::{AsFd, AsRawFd, OwnedFd, RawFd};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};

    use super::{Recorder, Streams, Transcript, STDERR, STDOUT};

    /// The `fstat` of descriptor `fd`.
    fn stat(fd: RawFd) -> Option<libc::stat> {
        let mut st = std::mem::MaybeUninit::<libc::stat>::uninit();
        // SAFETY: `fstat` writes the struct it is given (or fails, and it is not read).
        let r = unsafe { libc::fstat(fd, st.as_mut_ptr()) };
        // SAFETY: initialized by the successful call.
        (r == 0).then(|| unsafe { st.assume_init() })
    }

    /// Whether descriptor `fd` appends (`O_APPEND`): every write lands at the end, whatever
    /// descriptor it goes through.
    fn appends(fd: RawFd) -> bool {
        // SAFETY: plain system call on a descriptor number.
        let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
        flags != -1 && flags & libc::O_APPEND != 0
    }

    /// Whether descriptors 1 and 2 are ONE open file description (`2>&1`: one position).
    fn one_description() -> bool {
        #[cfg(target_os = "linux")]
        {
            /// `KCMP_FILE` of `<linux/kcmp.h>`.
            const KCMP_FILE: libc::c_long = 0;
            // SAFETY: plain system call comparing two descriptors of this very process.
            let r = unsafe {
                let pid = libc::c_long::from(libc::getpid());
                libc::syscall(
                    libc::SYS_kcmp,
                    pid,
                    pid,
                    KCMP_FILE,
                    1 as libc::c_long,
                    2 as libc::c_long,
                )
            };
            r == 0
        }
        #[cfg(not(target_os = "linux"))]
        {
            false
        }
    }

    /// Where descriptors 1 and 2 go ([`Streams`]); `None` when it cannot be told exactly.
    pub(super) fn probe() -> Option<Streams> {
        let (out, err) = (stat(1)?, stat(2)?);
        let kind = |s: &libc::stat| s.st_mode & libc::S_IFMT;
        if (out.st_dev, out.st_ino) == (err.st_dev, err.st_ino) {
            // One object. A pipe, a socket, a terminal keep no position: the bytes arrive in
            // write order through either descriptor. A file does only through ONE description
            // (`2>&1`) or when both descriptors append; else (`> f 2> f`: two positions) the
            // result depends on more than the order, so nothing is cached.
            let positionless = matches!(kind(&out), libc::S_IFIFO | libc::S_IFSOCK | libc::S_IFCHR);
            return (positionless || one_description() || (appends(1) && appends(2)))
                .then_some(Streams::Merged);
        }
        if kind(&out) == libc::S_IFCHR && kind(&err) == libc::S_IFCHR {
            if out.st_rdev == err.st_rdev {
                // One device through two nodes.
                return Some(Streams::Merged);
            }
            // SAFETY: plain system calls on descriptor numbers.
            if unsafe { libc::isatty(1) == 1 && libc::isatty(2) == 1 } {
                // Two terminals that may be one (`/dev/tty` is the controlling terminal).
                return None;
            }
        }
        Some(Streams::Separate)
    }

    /// What a capture shares with its readers.
    struct Shared {
        /// Set once descriptors 1 and 2 are back: a reader stops when its pipe is empty.
        closing: AtomicBool,
        /// Set when the transcript is not WHOLE (a reader failed, the real destination
        /// closed, a capture inside this one failed): nothing is stored.
        failed: AtomicBool,
        /// The first write to a real destination that failed (its stream and error): that
        /// output is lost, the command must not succeed ([`super::capture`]).
        lost: Mutex<Option<(u8, std::io::Error)>>,
        recorder: Mutex<Recorder>,
    }

    /// The thread capturing and its captures, innermost last (a unit may capture inside
    /// another one on the same thread; another thread does not capture while one does).
    struct Owner {
        thread: std::thread::ThreadId,
        stack: Vec<Arc<Shared>>,
    }

    static OWNER: Mutex<Option<Owner>> = Mutex::new(None);

    fn enter(shared: &Arc<Shared>) -> bool {
        let me = std::thread::current().id();
        let mut owner = OWNER.lock().unwrap_or_else(|p| p.into_inner());
        match &mut *owner {
            Some(o) if o.thread == me => {
                o.stack.push(Arc::clone(shared));
                true
            }
            Some(_) => false,
            None => {
                *owner = Some(Owner {
                    thread: me,
                    stack: vec![Arc::clone(shared)],
                });
                true
            }
        }
    }

    /// The innermost capture ends; one that was not whole makes the enclosing one not whole
    /// either (its output passed through it).
    fn leave() {
        let mut owner = OWNER.lock().unwrap_or_else(|p| p.into_inner());
        if let Some(o) = &mut *owner {
            let done = o.stack.pop();
            if let (Some(done), Some(outer)) = (done, o.stack.last()) {
                if done.failed.load(Ordering::SeqCst) {
                    outer.failed.store(true, Ordering::SeqCst);
                }
            }
            if o.stack.is_empty() {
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

    /// Make the read end `fd` non-blocking (a reader never waits in `read`).
    fn non_blocking(fd: RawFd) -> bool {
        // SAFETY: plain system calls on a descriptor this process owns.
        unsafe {
            let flags = libc::fcntl(fd, libc::F_GETFL);
            flags != -1 && libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) != -1
        }
    }

    /// A running capture.
    pub(super) struct Active {
        /// What descriptors 1 and 2 were before (restored at the end).
        saved: [OwnedFd; 2],
        readers: Vec<std::thread::JoinHandle<()>>,
        shared: Arc<Shared>,
        restored: bool,
        left: bool,
    }

    /// One reader's job: its stream, its pipe, where it copies the bytes live (teeing) and
    /// where profile lines go (silent).
    type Job = (u8, OwnedFd, Option<std::fs::File>, Option<std::fs::File>);

    impl Active {
        /// Point descriptors 1 and 2 at fresh pipes (`streams`) with their readers running;
        /// `None` — nothing changed — when that is not possible.
        pub(super) fn start(tee: bool, streams: Streams) -> Option<Active> {
            let shared = Arc::new(Shared {
                closing: AtomicBool::new(false),
                failed: AtomicBool::new(false),
                lost: Mutex::new(None),
                recorder: Mutex::new(Recorder::new(streams == Streams::Merged)),
            });
            if !enter(&shared) {
                return None;
            }
            let active = Self::open(tee, streams, shared);
            if active.is_none() {
                leave();
            }
            active
        }

        fn open(tee: bool, streams: Streams, shared: Arc<Shared>) -> Option<Active> {
            let stdout = std::io::stdout();
            let stderr = std::io::stderr();
            // No other thread prints while the descriptors change (Rust's own printing).
            let mut out_lock = stdout.lock();
            let err_lock = stderr.lock();
            let _ = out_lock.flush();
            let saved = [
                out_lock.as_fd().try_clone_to_owned().ok()?,
                err_lock.as_fd().try_clone_to_owned().ok()?,
            ];
            let copy = |fd: &OwnedFd| fd.try_clone().ok().map(std::fs::File::from);
            // Teeing, a reader copies its pipe to the real destination; silent, the reader of
            // stderr still shows the profile lines there. A copy that cannot be made fails
            // the start (the output would be lost).
            let live = |i: usize| -> Option<Option<std::fs::File>> {
                if tee {
                    copy(&saved[i]).map(Some)
                } else {
                    Some(None)
                }
            };
            let forward = || -> Option<Option<std::fs::File>> {
                if tee {
                    Some(None)
                } else {
                    copy(&saved[1]).map(Some)
                }
            };
            let (out_r, out_w) = std::io::pipe().ok()?;
            let (mut jobs, err_w): (Vec<Job>, Option<std::io::PipeWriter>) = match streams {
                // ONE pipe for both: the one destination is saved stdout's.
                Streams::Merged => (vec![(STDOUT, out_r.into(), live(0)?, forward()?)], None),
                Streams::Separate => {
                    let (err_r, err_w) = std::io::pipe().ok()?;
                    (
                        vec![
                            (STDOUT, out_r.into(), live(0)?, None),
                            (STDERR, err_r.into(), live(1)?, forward()?),
                        ],
                        Some(err_w),
                    )
                }
            };
            if !jobs
                .iter()
                .all(|(_, pipe, _, _)| non_blocking(pipe.as_raw_fd()))
            {
                return None;
            }
            // The readers start BEFORE anything is redirected: one that cannot start changes
            // nothing.
            let mut readers = Vec::new();
            for (stream, pipe, live, forward) in jobs.drain(..) {
                let mine = Arc::clone(&shared);
                let spawned = std::thread::Builder::new()
                    .name(format!("datum-capture-{stream}"))
                    .spawn(move || read_pipe(stream, pipe, live, forward, mine));
                match spawned {
                    Ok(h) => readers.push(h),
                    Err(_) => {
                        abandon(&shared, readers, out_w, err_w);
                        return None;
                    }
                }
            }
            let err_fd = err_w.as_ref().map_or(out_w.as_raw_fd(), |w| w.as_raw_fd());
            if !redirect(out_w.as_raw_fd(), 1) {
                abandon(&shared, readers, out_w, err_w);
                return None;
            }
            if !redirect(err_fd, 2) {
                redirect(saved[0].as_raw_fd(), 1);
                abandon(&shared, readers, out_w, err_w);
                return None;
            }
            drop(err_lock);
            drop(out_lock);
            // Descriptors 1 and 2 now hold the only write ends.
            drop(out_w);
            drop(err_w);
            Some(Active {
                saved,
                readers,
                shared,
                restored: false,
                left: false,
            })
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
            self.shared.closing.store(true, Ordering::SeqCst);
            for r in self.readers.drain(..) {
                if r.join().is_err() {
                    self.shared.failed.store(true, Ordering::SeqCst);
                }
            }
        }

        /// Restore the descriptors; what was printed, whether it is WHOLE, and the first write
        /// to a real destination that failed (that output is lost).
        pub(super) fn finish(mut self) -> (Transcript, bool, Option<(u8, std::io::Error)>) {
            self.restore();
            self.join();
            let recorder = std::mem::take(
                &mut *self
                    .shared
                    .recorder
                    .lock()
                    .unwrap_or_else(|p| p.into_inner()),
            );
            let (transcript, trusted) = recorder.finish();
            if !trusted {
                self.shared.failed.store(true, Ordering::SeqCst);
            }
            let whole = !self.shared.failed.load(Ordering::SeqCst);
            let lost = self
                .shared
                .lost
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .take();
            leave();
            self.left = true;
            (transcript, whole, lost)
        }
    }

    /// A start given up after the readers began: they see the end of their pipes and stop.
    fn abandon(
        shared: &Shared,
        readers: Vec<std::thread::JoinHandle<()>>,
        out_w: std::io::PipeWriter,
        err_w: Option<std::io::PipeWriter>,
    ) {
        shared.closing.store(true, Ordering::SeqCst);
        drop(out_w);
        drop(err_w);
        for r in readers {
            let _ = r.join();
        }
    }

    impl Drop for Active {
        /// A capture not finished (a panic in [`Active::finish`]'s caller): the descriptors go
        /// back and the output still arrives.
        fn drop(&mut self) {
            self.restore();
            self.join();
            if !self.left {
                self.shared.failed.store(true, Ordering::SeqCst);
                leave();
                self.left = true;
            }
        }
    }

    /// One reader: copy the pipe to `live` (teeing), record it (profile lines to `forward`
    /// when silent), until the end of the pipe — or, once `closing`, until it is empty. The
    /// pipe is non-blocking: `read` never waits, `poll` does.
    fn read_pipe(
        stream: u8,
        pipe: OwnedFd,
        mut live: Option<std::fs::File>,
        mut forward: Option<std::fs::File>,
        shared: Arc<Shared>,
    ) {
        let fd = pipe.as_raw_fd();
        let mut buf = vec![0u8; 64 * 1024];
        loop {
            // Read BEFORE the decision: found empty after `closing` was set, the pipe holds
            // every byte written before the descriptors went back — none is left.
            let closing = shared.closing.load(Ordering::SeqCst);
            // SAFETY: reading into a buffer this thread owns, at most its length.
            let n = unsafe { libc::read(fd, buf.as_mut_ptr().cast(), buf.len()) };
            if n == 0 {
                // Every write end is closed.
                return;
            }
            if n < 0 {
                match std::io::Error::last_os_error().kind() {
                    std::io::ErrorKind::Interrupted => continue,
                    std::io::ErrorKind::WouldBlock => {
                        if closing {
                            return;
                        }
                        let mut pfd = libc::pollfd {
                            fd,
                            events: libc::POLLIN,
                            revents: 0,
                        };
                        // SAFETY: one valid pollfd for a descriptor this thread owns.
                        let ready = unsafe { libc::poll(&mut pfd, 1, 20) };
                        if ready < 0
                            && std::io::Error::last_os_error().kind()
                                != std::io::ErrorKind::Interrupted
                        {
                            // Waiting failed: wait by sleeping (the next read still drains).
                            std::thread::sleep(std::time::Duration::from_millis(1));
                        }
                        continue;
                    }
                    _ => {
                        // The pipe cannot be read: the transcript is not whole. Closing it
                        // (the return) makes the unit's next write fail loudly instead of
                        // blocking on a full pipe.
                        shared.failed.store(true, Ordering::SeqCst);
                        return;
                    }
                }
            }
            let bytes = &buf[..n as usize];
            if let Some(f) = live.as_mut() {
                if let Err(e) = f.write_all(bytes) {
                    // The real destination is gone (`datum … | head` closed it) or full: nothing
                    // is stored, the output is LOST (the capture then fails as the unit's own
                    // write would have), and the pipe closes (the return), so the unit's next
                    // write fails as it would have written to the destination itself.
                    shared.failed.store(true, Ordering::SeqCst);
                    shared
                        .lost
                        .lock()
                        .unwrap_or_else(|p| p.into_inner())
                        .get_or_insert((stream, e));
                    return;
                }
            }
            shared
                .recorder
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
            stamps: Vec::new(),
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
            assert_eq!(
                decode_entry(&bytes[..n], "{\"k\":1}"),
                None,
                "truncated at {n}"
            );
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

    // Value: protects=profile lines (timings of one run) and the gate cache's notes on its own
    // state are never stored, every other byte is, in order, split lines and an unfinished
    // last line included, and stderr bytes are recorded as they arrive unless they may still
    // begin a line left out; fails_when=a profile line is replayed (a warm run's stderr shows
    // a cold run's timings), a cache note is frozen into a report, or a line split over two
    // writes is lost / reordered; why_new=new recorder; seam=none; no_claim=the descriptor
    // redirection (CLI tests)
    #[test]
    fn the_recorder_keeps_every_byte_but_the_profile_lines_and_cache_notes() {
        let mut forwarded = Vec::new();
        let mut fwd = |l: &[u8]| forwarded.extend_from_slice(l);
        let mut r = Recorder::new(false);
        r.feed(STDOUT, b"a\nb", &mut fwd);
        r.feed(STDERR, b"warn", &mut fwd);
        r.feed(
            STDERR,
            b"ing\n[assembly-profile] x: 1.0 s\n[export-pro",
            &mut fwd,
        );
        r.feed(STDOUT, b"c\n", &mut fwd);
        r.feed(
            STDERR,
            b"file] y\nnote: motion verdict reused from cache (key 12)\nerror: e\n  [assembly-profile] not at the start\n[assem\nnote: the gate",
            &mut fwd,
        );
        r.feed(
            STDERR,
            b" verdict could not be cached: full\nlast [",
            &mut fwd,
        );
        let (t, trusted) = r.finish();
        assert!(trusted);
        assert_eq!(t.stream(STDOUT), b"a\nbc\n");
        assert_eq!(
            t.stream(STDERR),
            &b"warning\nerror: e\n  [assembly-profile] not at the start\n[assem\nlast ["[..]
        );
        assert_eq!(
            forwarded,
            b"[assembly-profile] x: 1.0 s\n[export-profile] y\n"
        );
        // The order of the streams is kept chunk by chunk; `warn` (which begins no line left
        // out) is recorded before the `ing` that completes it arrives.
        let streams: Vec<u8> = t.chunks.iter().map(|c| c.0).collect();
        assert_eq!(streams, vec![STDOUT, STDERR, STDOUT, STDERR]);
        let mut r = Recorder::new(false);
        r.feed(STDERR, b"warn", &mut |_| {});
        r.feed(STDOUT, b"x\n", &mut |_| {});
        let (t, _) = r.finish();
        assert_eq!(
            t.chunks,
            vec![(STDERR, b"warn".to_vec()), (STDOUT, b"x\n".to_vec())]
        );
    }

    // Value: protects=with ONE destination (merged streams) the recorder keeps the program's
    // write order as one stream, leaves the cache notes out, and distrusts a transcript a
    // profile line reached; fails_when=a merged transcript loses or reorders a byte, freezes a
    // cache note, or is stored although a profile line may have split a report line in it;
    // why_new=merged mode; seam=none; no_claim=the descriptor redirection (CLI tests)
    #[test]
    fn a_merged_recorder_keeps_the_write_order_and_distrusts_profile_lines() {
        let mut r = Recorder::new(true);
        let mut none = |_: &[u8]| panic!("nothing is forwarded");
        r.feed(
            STDOUT,
            b"FAIL: a\n\x1b[31merror\x1b[0m: b\nnote: motion verdict",
            &mut none,
        );
        r.feed(
            STDOUT,
            b" reused from cache (key 1)\nOK: c\nno newline",
            &mut none,
        );
        let (t, trusted) = r.finish();
        assert!(trusted);
        assert_eq!(
            t.chunks,
            vec![(
                STDOUT,
                b"FAIL: a\n\x1b[31merror\x1b[0m: b\nOK: c\nno newline".to_vec()
            )]
        );
        let mut forwarded = Vec::new();
        let mut r = Recorder::new(true);
        r.feed(STDOUT, b"a\n[assembly-profile] t: 1 s\nb\n", &mut |l| {
            forwarded.extend_from_slice(l)
        });
        let (t, trusted) = r.finish();
        assert!(!trusted, "a profile line in the merged stream: not stored");
        assert_eq!(t.stream(STDOUT), b"a\nb\n");
        assert_eq!(forwarded, b"[assembly-profile] t: 1 s\n");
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
            sha_hex(
                material("assembly", &digest(d, s), inputs)
                    .expect("a key")
                    .as_bytes(),
            )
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
            k(
                &d,
                &SourceMap::single("a.datum", format!("{src} ")),
                &(1, "x")
            )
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
            sha_hex(
                material("spring-root", &digest(&d, &source), &(1, "x"))
                    .expect("a key")
                    .as_bytes()
            )
        );
        // Every switch the checks read.
        let m = material("assembly", &digest(&d, &source), &()).expect("a key");
        for v in crate::gate_cache::SWITCHES {
            assert!(m.contains(&format!("\"{v}\"")), "{v} in {m}");
        }
        for v in [
            "DATUM_CONCURRENT_PHASES",
            "DATUM_SPRING_ROOT_THREADS",
            "DATUM_ASSEMBLY_LANES",
        ] {
            assert!(!m.contains(v), "{v} changes no output: not in {m}");
        }
        assert!(m.contains(crate::gate_cache::SOURCE_HASH));
        // The build's features and how the output is recorded.
        assert!(
            m.contains(&format!("occt={}", cfg!(feature = "occt"))),
            "{m}"
        );
        assert!(m.contains("\"streams\":"), "{m}");
    }

    // Value: protects=a verdict and a gate result made with one font file are not taken for
    // another one under the same name: the letters are part of the design; fails_when=a text is
    // compared by its characters and size only; why_new=no other import reaches the design as
    // what its file held; no_claim=the builtins that make a text
    #[test]
    fn another_font_file_is_another_key() {
        use datum_core::text::{Font, FontLetters, LetterSource, PlacedLetter, TextProfile};
        let fonts = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../datum-core/tests/fixtures/fonts");
        let labelled = |file: &str| {
            let bytes = std::fs::read(fonts.join(file)).expect("a font");
            let letters = FontLetters::new(Font::new("brand.ttf", bytes).expect("a font"), 5.0);
            let run = letters.run("A").expect("an A");
            let mut d = design("fn main() { process fdm; emit box(9mm, 9mm, 1mm); }");
            d.add_profile(datum_core::ir::Profile::Text(Box::new(TextProfile {
                content: "A".into(),
                shapes: vec![letters.shape(run.letters[0].key)],
                letters: vec![PlacedLetter {
                    ch: 'A',
                    shape: 0,
                    at: (0.0, 0.0),
                }],
            })));
            let source = SourceMap::single("a.datum", "");
            let gate = crate::gate_cache::cache_key(&d, &[], "7.9.1").hex;
            let verdict = material("assembly", &digest(&d, &source), &()).expect("a key");
            (gate, verdict)
        };
        let first = labelled("NotoSans-subset.ttf");
        assert_eq!(first, labelled("NotoSans-subset.ttf"));
        // The same letters but for the curves of the A's hole.
        let other = labelled("NotoSans-subset.otf");
        assert!(first.0 != other.0 && first.1 != other.1);
    }

    /// An imported asset at `path` (a descriptor as the rooted loader leaves it).
    fn asset(path: &std::path::Path, root: &std::path::Path) -> datum_core::ir::ImportedAsset {
        datum_core::ir::ImportedAsset {
            path: path.to_string_lossy().into_owned(),
            format: datum_core::ir::AssetFormat::Step,
            content_hash: None,
            root: Some(root.to_string_lossy().into_owned()),
            span: datum_core::Span::new(0, 1),
        }
    }

    // Value: protects=the verdict key's asset fingerprint covers EVERYTHING the import reads,
    // read only through the import's own guard: a STEP that names other files, a FIFO and a
    // symlink out of the project root stand the cache down instead of being keyed, and a file
    // replaced since it was fingerprinted stores nothing; fails_when=a STEP with external
    // references is keyed by its own bytes only (a changed referenced component serves a
    // stale PASS), the digest opens a FIFO (the command blocks) or follows a symlink out of
    // the root, or a verdict on a file replaced mid-run is stored under the old revision's
    // key; why_new=reviews found the digest reading assets unguarded, blind to STEP external
    // references and to a replacement during the run; seam=none; no_claim=the import's own
    // handling of those files (geom.rs's E0445 / E0458, the kernel's ExternRefs), and a file
    // replaced before the digest is taken.
    #[cfg(unix)]
    #[test]
    fn an_asset_is_fingerprinted_whole_through_the_import_guard() {
        let dir = tempfile::tempdir().expect("dir");
        let root = std::fs::canonicalize(dir.path()).expect("root");
        let plain = root.join("plain.step");
        std::fs::write(
            &plain,
            "ISO-10303-21;\nDATA;\n#1=PRODUCT('a','a','',());\nENDSEC;\n",
        )
        .expect("write");
        let (digest, stamp) = asset_digest(&asset(&plain, &root)).expect("a plain STEP is keyed");
        assert_eq!(digest, sha_hex(&std::fs::read(&plain).expect("read")));
        // Replaced since it was fingerprinted (another revision renamed over it, the same
        // size): its verdict is not stored.
        let stamps = [(plain.to_string_lossy().into_owned(), stamp)];
        assert_eq!(changed_asset(&stamps), None, "unchanged");
        let next = root.join("next.step");
        std::fs::write(
            &next,
            "ISO-10303-21;\nDATA;\n#1=PRODUCT('b','b','',());\nENDSEC;\n",
        )
        .expect("write");
        std::fs::rename(&next, &plain).expect("replace");
        assert_eq!(changed_asset(&stamps), Some(stamps[0].0.as_str()));

        let external = root.join("external.step");
        std::fs::write(
            &external,
            "ISO-10303-21;\nDATA;\n#7=Document_File('part.stp','',#8,#9,'',());\nENDSEC;\n",
        )
        .expect("write");
        let why = asset_digest(&asset(&external, &root)).expect_err("names another file");
        assert!(why.contains("references other files"), "{why}");

        let fifo = root.join("fifo.step");
        let c = std::ffi::CString::new(fifo.to_string_lossy().as_bytes()).expect("path");
        // SAFETY: a plain system call on a NUL-terminated path this test owns.
        assert_eq!(unsafe { libc::mkfifo(c.as_ptr(), 0o600) }, 0, "mkfifo");
        let why = asset_digest(&asset(&fifo, &root)).expect_err("a FIFO is never opened");
        assert!(why.contains("not a regular file"), "{why}");

        let outside = tempfile::tempdir().expect("dir");
        let target = outside.path().join("secret.step");
        std::fs::write(&target, "ISO-10303-21;").expect("write");
        let link = root.join("link.step");
        std::os::unix::fs::symlink(&target, &link).expect("symlink");
        let why = asset_digest(&asset(&link, &root)).expect_err("outside the root");
        assert!(why.contains("outside the project root"), "{why}");
    }

    /// A minimal STEP file whose DATA section holds `records`.
    fn step_with(records: &str) -> Vec<u8> {
        format!(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #7=PRODUCT('part','part','',(#8));\n{records}\nENDSEC;\nEND-ISO-10303-21;\n"
        )
        .into_bytes()
    }

    /// Whether the STEP file of `records(keyword)` names other files, for `keyword` in upper,
    /// lower and mixed case — one verdict per spelling.
    fn named_in_every_case(keyword: &str, records: impl Fn(&str) -> String) -> Vec<bool> {
        let mixed: String = keyword
            .chars()
            .enumerate()
            .map(|(i, c)| {
                if i % 2 == 0 {
                    c.to_ascii_lowercase()
                } else {
                    c
                }
            })
            .collect();
        [keyword.to_string(), keyword.to_ascii_lowercase(), mixed]
            .iter()
            .map(|k| names_other_files(&step_with(&records(k))))
            .collect()
    }

    // Value: protects=a STEP whose APPLIED_DOCUMENT_REFERENCE names a `DOCUMENT_FILE` (the
    // reference OCCT writes) stands the verdict cache down, in any case; fails_when=the scan
    // misses the long keyword (a changed referenced file serves a stale verdict);
    // why_new=the scan's keyword set grew (DCMFL, PDWAD); seam=none; no_claim=OCCT's
    // resolution of the reference (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn a_document_file_names_another_file() {
        let found = named_in_every_case("DOCUMENT_FILE", |k| {
            format!(
                "#53={k}('extpart.stp','',$,#54,'',$);\n\
                 #60=APPLIED_DOCUMENT_REFERENCE(#53,'',(#27));"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=the AP214 SHORT name of a document file, `DCMFL`, stands the cache down
    // like `DOCUMENT_FILE` (OCCT resolves it alike); fails_when=only the long keyword is
    // scanned (the reviewer's stale PASS: main.stp unchanged, its referenced part grown into
    // a collision); why_new=review finding p1/outside-voice#3; seam=none; no_claim=OCCT's
    // resolution of the reference (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn the_short_name_dcmfl_names_another_file() {
        let found = named_in_every_case("DCMFL", |k| {
            format!(
                "#53={k}('extpart.stp','',$,#54,'',$);\n\
                 #60=APPLIED_DOCUMENT_REFERENCE(#53,'',(#27));"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=a product definition WITH ASSOCIATED DOCUMENTS (AP203: its documents'
    // names are file names OCCT loads, a plain DOCUMENT, no DOCUMENT_FILE anywhere) stands the
    // cache down; fails_when=only document-file keywords are scanned; why_new=review finding
    // p1/outside-voice#3; seam=none; no_claim=OCCT's resolution of the reference
    // (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn a_product_definition_with_associated_documents_names_another_file() {
        let found = named_in_every_case("PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS", |k| {
            format!(
                "#27={k}('design','',#28,#31,(#45));\n\
                 #45=DOCUMENT('','extpart.stp',$,#46);"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=the short name `PDWAD` of that product definition stands the cache down
    // too; fails_when=only its long keyword is scanned; why_new=review finding
    // p1/outside-voice#3; seam=none; no_claim=OCCT's resolution of the reference
    // (cli_verdict_cache_external_refs.rs runs it).
    #[test]
    fn the_short_name_pdwad_names_another_file() {
        let found = named_in_every_case("PDWAD", |k| {
            format!(
                "#27={k}('design','',#28,#31,(#45));\n\
                 #45=DOCUMENT('','extpart.stp',$,#46);"
            )
        });
        assert_eq!(found, [true; 3]);
    }

    // Value: protects=a self-contained STEP keeps its verdicts cached (documents, document
    // types and document references that name no file are not references), and a keyword is
    // found at either end of the bytes but not as a cut-off prefix; fails_when=the scan
    // widens to every document entity (the cache stands down for files OCCT reads alone) or
    // reads past the end; why_new=the hand-written one-pass scan; seam=none; no_claim=none.
    #[test]
    fn a_self_contained_step_names_no_other_file() {
        let alone = step_with(
            "#27=PRODUCT_DEFINITION('design','',#28,#31);\n#45=DOCUMENT('','spec',$,#46);\n\
             #46=DOCUMENT_TYPE('');\n#60=APPLIED_DOCUMENT_REFERENCE(#45,'',(#27));\n\
             #61=PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENT('x');",
        );
        assert!(!names_other_files(&alone));
        for bytes in [&b"PDWAD"[..], b"(DCMFL", b"x document_file", b"Pdwad("] {
            assert!(
                names_other_files(bytes),
                "{:?}",
                String::from_utf8_lossy(bytes)
            );
        }
        for bytes in [&b"PDWA"[..], b"DCMF", b"DOCUMENT_FIL", b"", b"D", b"P"] {
            assert!(
                !names_other_files(bytes),
                "{:?}",
                String::from_utf8_lossy(bytes)
            );
        }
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
