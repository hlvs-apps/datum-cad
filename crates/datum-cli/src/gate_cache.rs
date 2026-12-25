//! The PRE-WRITE GATE's verdict cache (`DATUM_GATE_CACHE`).
//!
//! The D13 gate — every retained joint's kernel proofs and each jointed deliverable's
//! collision-free insertion order — is by far the slowest part of `datum assembly` /
//! `verify` / `export` on a jointed design (minutes on a chain loop, hours on the conveyor
//! machine), and it is a deterministic function of the design. This cache stores that
//! verdict so a later command on the UNCHANGED design (`datum assembly`, then `datum
//! export`; a re-export) reuses it instead of re-proving.
//!
//! ## The trust model (the FEM result cache's, `datum_fem::cache`)
//!
//! An entry is reused only when EVERYTHING the verdict depends on is equal — the key
//! material is SHA-256'd into the entry's file name and stored in full in the entry, and a
//! load compares it byte for byte:
//!
//! - the cache format version and the datum version (`VERSION`);
//! - [`SOURCE_HASH`], a build-time SHA-256 of the compiler sources that compute verdicts
//!   (all of `datum-core/src`, the `datum-occt` shim, this crate's `src` — `build.rs`):
//!   any code change misses;
//! - the version of the kernel (or `stub` for the dependency-free backend);
//! - the exact IR: SHA-256 of the `Debug` rendering of the [`Design`] AND of what that
//!   rendering omits but a cached verdict's text reads: its manufacturing record (omitted
//!   for a pre-W2 design) and its member-name tables `union_names` / `spread_names` (the
//!   order detail and the chain diagnostics name members by them, so a same-length rename
//!   must miss). The IR includes spring specifications, sites, stops and loads when present,
//!   so changing them invalidates spring mounting steps cached with a jointed order;
//! - the CONTENT (SHA-256) of every imported asset file the IR references. With a file that
//!   cannot be fingerprinted whole (a STEP that names other files, which the kernel reads too)
//!   nothing is stored or reused, nor is a verdict stored when a file changed during the run
//!   ([`crate::imported_files`]);
//! - the deliverable roots (the `emit`s' shapes, in order);
//! - every switch the proofs read: `DATUM_JOINT_KERNEL`, `DATUM_JOINT_MEMO`,
//!   `DATUM_INSERTION_EXHAUSTIVE`, `DATUM_GEOM_MEMO`, `DATUM_MESH_COLLISION`,
//!   `DATUM_LOWERING_MEMO`, `DATUM_GEOM_CACHE`, `DATUM_PARALLEL_LOWERING` (a memo, cache or
//!   parallel path switched off must not be defeated by a warm entry stored with it on), and
//!   what OpenCascade reads from the environment itself (`CSF_…`; both are
//!   [`Program::switches`]). (`--allow-indeterminate` does not
//!   change a verdict — only whether an INDETERMINATE one may be written — so it is not
//!   part of the key.)
//!
//! A threaded ride also requires the circulation verdict from `datum simulate --motion`.
//! Its cache key uses the same material scoped to the emitted root, with `verdict: "motion"`.
//! The entry stores the verdict, the smallest certified link-against-structure clearance,
//! the report text and the diagnostics. Every command that computes the verdict stores it.
//!
//! A FAIL or INDETERMINATE verdict is cached like a PASS: a re-run reports the same
//! failure, fast. The stored value is what the analytic proofs cannot recompute cheaply —
//! every joint's KERNEL proofs and every jointed deliverable's insertion order; the
//! analytic proofs re-run on load (milliseconds) and the report is rebuilt exactly
//! ([`datum_core::joint::report_for_with`]).
//!
//! ## Location, size, failures
//!
//! `DATUM_GATE_CACHE` names the directory (`off` / empty disables the cache); unset, it is
//! `$XDG_CACHE_HOME/datum/gate`, else `$HOME/.cache/datum/gate` (none when neither is set).
//! Capped at `DATUM_GATE_CACHE_MAX_MB` MiB (default 256): after a store, the least recently
//! used entries (modification time, refreshed on every hit; ties by name) are evicted. A
//! missing, unreadable, corrupt or foreign entry is a miss. Storing is best effort: entries
//! are written to a uniquely named temporary file in the directory and renamed into place
//! (`tempfile::NamedTempFile::persist`), never seen half-written; a failed store is a
//! `note:`, never a lost verdict.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use datum_core::discharge::Status;
use datum_core::geom::asset::FileStamp;
use datum_core::ir::{Design, ShapeId};
use datum_core::joint::{KernelProof, ProofLine};
use sha2::{Digest, Sha256};

use crate::imported_files::{changed_asset, fingerprints};
use crate::sources::Program;

/// Bump when the stored format changes (the source hash covers every code change).
pub const CACHE_FORMAT_VERSION: u32 = 9;

/// The file extension of a [`crate::verdict_cache`] entry in the same directory: the
/// rendered check reports share the directory, the switch and the cap with the gate
/// verdicts, never a file name.
pub(crate) const BLOB_EXTENSION: &str = "verdict";

/// Default size cap of the cache directory: 256 MiB.
pub const DEFAULT_CACHE_MAX_BYTES: u64 = 256 * 1024 * 1024;

/// SHA-256 of the verdict-computing compiler sources (see the module docs, `build.rs`).
pub const SOURCE_HASH: &str = env!("DATUM_GATE_SOURCE_HASH");

/// The datum version (the repository's `VERSION` file).
pub(crate) const DATUM_VERSION: &str =
    include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../VERSION"));

/// The proof switches read from the environment (part of the key, [`Program::switches`]) — every
/// memo and cache switch included: a run with one switched off must compute, never reuse an
/// entry stored with it on.
pub(crate) const SWITCHES: [&str; 9] = [
    "DATUM_JOINT_KERNEL",
    "DATUM_JOINT_MEMO",
    "DATUM_INSERTION_EXHAUSTIVE",
    "DATUM_GEOM_MEMO",
    "DATUM_MESH_COLLISION",
    datum_core::geom::LOWERING_MEMO_ENV,
    "DATUM_GEOM_CACHE",
    datum_core::geom::parallel::PARALLEL_LOWERING_ENV,
    // `datum_occt::shared_meshes::SHARED_MESHES_ENV` (the kernel crate is optional here).
    "DATUM_SHARED_MESHES",
];

/// A gate verdict: what the gate cannot recompute cheaply.
#[derive(Clone, Debug, PartialEq)]
pub struct Verdict {
    /// Every joint's kernel proofs, in joint-row order.
    pub kernel: Vec<KernelProof>,
    /// Each jointed deliverable's insertion order, by scope index.
    pub orders: Vec<(usize, datum_core::insertion::InsertionOrder)>,
}

/// A ride design's CIRCULATION verdict (the motion check of every ride).
#[derive(Clone, Debug, PartialEq)]
pub struct MotionVerdict {
    /// PASS / FAIL / INDETERMINATE over every ride.
    pub status: Status,
    /// The smallest certified clearance (mm) of a link (or a part it carries) against the
    /// structure over the circulation (`+inf` when no such pair; `NaN` unmeasured).
    pub shared_margin: f64,
    /// The report (`datum simulate --motion`'s stdout, without the timings).
    pub report: String,
    /// Its diagnostics (E0757–E0759, W0750).
    pub diagnostics: Vec<datum_core::Diagnostic>,
}

/// An opaque cache key: the hex SHA-256 (the entry's file stem) and the key material.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CacheKey {
    /// Lower-case hex SHA-256 of `material`.
    pub hex: String,
    material: String,
    /// The imported files as `material` has them ([`fingerprints`]); `Err`: why it cannot have
    /// them, and then the cache is not used.
    imported: Result<Vec<(String, FileStamp)>, String>,
}

/// The cache directory and its size cap.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GateCache {
    dir: PathBuf,
    max_bytes: u64,
}

pub(crate) fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

pub(crate) fn sha_hex(data: &[u8]) -> String {
    hex(&Sha256::digest(data))
}

/// The key material of a gate verdict over `design`'s deliverables `roots`, computed by
/// the kernel `kernel_version` (see the module docs). One JSON object — every field a
/// string or a list, so the material is canonical (`serde_json` writes keys in this order).
pub fn cache_key(design: &Design, roots: &[ShapeId], kernel_version: &str) -> CacheKey {
    key_of(design, roots, kernel_version, "joints")
}

/// The key of a ride design's MOTION verdict ([`MotionVerdict`]): [`cache_key`]'s material
/// for the `motion` verdict.
pub fn motion_key(design: &Design, roots: &[ShapeId], kernel_version: &str) -> CacheKey {
    key_of(design, roots, kernel_version, "motion")
}

fn key_of(design: &Design, roots: &[ShapeId], kernel_version: &str, verdict: &str) -> CacheKey {
    #[derive(serde::Serialize)]
    struct Material<'a> {
        format: u32,
        verdict: &'a str,
        program: Program,
        ir_sha256: String,
        manufacturing_sha256: String,
        /// The member-name tables the IR's `Debug` omits (presentation only — but the
        /// cached order detail and chain diagnostics are written with them).
        union_names_sha256: String,
        spread_names_sha256: String,
        assets: Vec<(String, String)>,
        roots: Vec<usize>,
    }
    let (assets, imported) = match fingerprints(design) {
        Ok(files) => (files.contents, Ok(files.stamps)),
        Err(why) => (Vec::new(), Err(why)),
    };
    let m = Material {
        format: CACHE_FORMAT_VERSION,
        verdict,
        program: Program {
            kernel_version: kernel_version.to_string(),
            ..Program::current()
        },
        ir_sha256: sha_hex(format!("{design:?}").as_bytes()),
        manufacturing_sha256: sha_hex(format!("{:?}", design.manufacturing).as_bytes()),
        union_names_sha256: sha_hex(format!("{:?}", design.union_names).as_bytes()),
        spread_names_sha256: sha_hex(format!("{:?}", design.spread_names).as_bytes()),
        assets,
        roots: roots.iter().map(|r| r.0).collect(),
    };
    // Plain strings and numbers: serializing cannot fail; an empty material would only be
    // a guaranteed miss.
    let material = serde_json::to_string(&m).unwrap_or_default();
    CacheKey {
        hex: sha_hex(material.as_bytes()),
        material,
        imported,
    }
}

// ---- the stored form (owned, serde) ------------------------------------------------

#[derive(serde::Serialize, serde::Deserialize)]
struct LineRec {
    status: u8,
    /// `f64::to_bits` (bit-exact, and NaN / infinity survive).
    margin: Option<u64>,
    detail: String,
    code: String,
    fix: String,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct KernelRec {
    connector: usize,
    intact: LineRec,
    attached: LineRec,
    cross_check: LineRec,
    free_bodies: LineRec,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct DiagRec {
    severity: u8,
    message: String,
    span: (usize, usize),
    labels: Vec<((usize, usize), String)>,
    code: Option<String>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct OrderRec {
    scope: usize,
    outcome: u8,
    order: Vec<usize>,
    blocked: Vec<usize>,
    detail: String,
    chain_diagnostics: Vec<DiagRec>,
    /// The certified withdrawal axis per member (the mounting instructions' directions),
    /// every component `f64::to_bits` like [`LineRec::margin`].
    withdrawals: Vec<Option<[u64; 3]>>,
    /// The search's maneuvers (the instructions' "Move … together" steps).
    maneuvers: Vec<ManeuverRec>,
    /// An L-shaped withdrawal's first leg per member (axis, length), `f64::to_bits`.
    withdrawal_pre: Vec<Option<([u64; 3], u64)>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    fastener_paths: Vec<FastenerPathRec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    rigid_paths: Vec<RigidPathRec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    spring_steps: Vec<SpringStepRec>,
    /// The pre-assembled groups (members in pre-assembly order, axis `f64::to_bits`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    subassemblies: Vec<(Vec<usize>, [u64; 3])>,
    /// The carries ([`datum_core::insertion::Carry`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    carries: Vec<CarryRec>,
    /// The pose the parts are put together in ([`datum_core::mounting_pose::MountingPose`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    mounting_pose: Option<MountingPoseRec>,
    /// The carriages threaded in along their paths, the tracks threaded over theirs
    /// ([`datum_core::insertion::threading::Threading`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    threadings: Vec<ThreadingRec>,
    /// The bolts and panel nuts ([`datum_core::insertion::HardwareStep`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    hardware: Vec<HardwareRec>,
    /// Those that cannot go in ([`datum_core::insertion::StuckHardware`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    stuck_hardware: Vec<StuckHardwareRec>,
    /// How the rides' chains go in ([`datum_core::ride_assembly::ChainWay`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    chain_ways: Vec<ChainWayRec>,
    /// What the retained joints add to the withdrawals ([`datum_core::insertion::JointWay`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    joint_ways: Vec<(usize, JointWayRec)>,
}

/// Straight legs: axis and length, `f64::to_bits`.
type LegRec = ([u64; 3], u64);

/// A bolt's screw and washer (standard parts); a panel nut has no screw.
#[derive(serde::Serialize, serde::Deserialize)]
struct HardwareKindRec {
    screw: Option<usize>,
    washer: Option<usize>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct HardwareRec {
    connector: usize,
    kind: HardwareKindRec,
    members: [usize; 2],
    after: usize,
    bench: bool,
    displaced: usize,
    legs: Vec<LegRec>,
    engaged: u64,
    turning: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    path: Option<RigidPathRec>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct StuckHardwareRec {
    connector: usize,
    kind: HardwareKindRec,
    blocker: Option<usize>,
    why: String,
}

/// A [`datum_core::insertion::JointWay`], `f64::to_bits`.
#[derive(serde::Serialize, serde::Deserialize)]
enum JointWayRec {
    Turned([u64; 3], [u64; 3], u64),
    Parked(u64),
}

/// A chain's way in: its links lowered (`links`: members, the way out), or `threaded`.
#[derive(serde::Serialize, serde::Deserialize)]
struct ChainWayRec {
    ride: usize,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    links: Vec<(Vec<usize>, LegRec)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    threaded: Option<ThreadedChainRec>,
}

/// [`datum_core::ride_assembly::ChainInto::Threaded`], every number `f64::to_bits`.
#[derive(serde::Serialize, serde::Deserialize)]
struct ThreadedChainRec {
    entry: u64,
    out: Option<[u64; 3]>,
    travel: u64,
    window: [u64; 2],
}

#[derive(serde::Serialize, serde::Deserialize)]
struct ThreadingRec {
    member: usize,
    connector: usize,
    entry: u64,
    seat: u64,
    clear: u64,
    samples: usize,
    with: Vec<usize>,
    along: Vec<usize>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct MountingPoseRec {
    emitted: Option<usize>,
    joint: usize,
    at: u64,
    to: u64,
    member: usize,
    direction: [u64; 3],
    redrawn: Vec<usize>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct FastenerPathRec {
    member: usize,
    pivot: [u64; 3],
    axis: [u64; 3],
    poses: Vec<([u64; 3], u64)>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct RigidPathRec {
    member: usize,
    pivot: [u64; 3],
    threaded_lead: bool,
    joints: Vec<PathJointRec>,
    poses: Vec<([u64; 3], [u64; 3], [u64; 2])>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct PathJointRec {
    members: Vec<usize>,
    connector: usize,
    angular: bool,
    axis: [u64; 3],
    origin: [u64; 3],
}

/// One carry; its stroke `f64::to_bits` like [`LineRec::margin`].
#[derive(serde::Serialize, serde::Deserialize)]
struct CarryRec {
    closer: usize,
    carriers: Vec<usize>,
    stroke: u64,
    threads: Vec<(usize, usize)>,
    /// Carrier groups in pre-assembly order. Older records have one unit per guide.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    carrier_groups: Vec<Vec<usize>>,
    #[serde(default)]
    center_coils: bool,
}

fn is_zero(x: &u8) -> bool {
    *x == 0
}

#[derive(serde::Serialize, serde::Deserialize)]
struct SpringStepRec {
    #[serde(default, skip_serializing_if = "is_zero")]
    action: u8,
    site: usize,
    seat: usize,
    closer: usize,
    seat_origin: [u64; 3],
    approach: [u64; 3],
    stroke: u64,
    peak_force: u64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    guide_entries: Vec<(usize, u64)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    hub_entry_angle: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    release_at_stop: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    held_until: Option<usize>,
}

/// One maneuver; its floats `f64::to_bits` like [`LineRec::margin`].
#[derive(serde::Serialize, serde::Deserialize)]
struct ManeuverRec {
    members: Vec<usize>,
    axis: [u64; 3],
    distance: u64,
    after_removed: usize,
    connector: usize,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct MotionRec {
    status: u8,
    /// `f64::to_bits`.
    shared_margin: u64,
    report: String,
    diagnostics: Vec<DiagRec>,
}

#[derive(serde::Serialize, serde::Deserialize)]
struct Entry {
    format: u32,
    key: String,
    kernel: Vec<KernelRec>,
    orders: Vec<OrderRec>,
    #[serde(default)]
    motion: Option<MotionRec>,
}

fn status_code(s: Status) -> u8 {
    match s {
        Status::Pass => 0,
        Status::Fail => 1,
        Status::Indeterminate => 2,
    }
}

fn status_of(c: u8) -> Option<Status> {
    match c {
        0 => Some(Status::Pass),
        1 => Some(Status::Fail),
        2 => Some(Status::Indeterminate),
        _ => None,
    }
}

/// A stored code back as the `&'static str` a [`ProofLine`] carries: the codes are a
/// small fixed set, leaked once per distinct code per process (a CLI run is short-lived).
fn static_code(code: &str) -> &'static str {
    use std::sync::Mutex;
    static CODES: Mutex<Vec<&'static str>> = Mutex::new(Vec::new());
    if code.is_empty() {
        return "";
    }
    let mut known = CODES.lock().unwrap_or_else(|p| p.into_inner());
    if let Some(c) = known.iter().find(|c| **c == code) {
        return c;
    }
    let leaked: &'static str = Box::leak(code.to_string().into_boxed_str());
    known.push(leaked);
    leaked
}

/// A vector stored bit-exactly (`f64::to_bits` per component).
fn vec_bits(v: [f64; 3]) -> [u64; 3] {
    v.map(f64::to_bits)
}

/// A vector stored by [`vec_bits`] back.
fn vec_of_bits(b: [u64; 3]) -> [f64; 3] {
    b.map(f64::from_bits)
}

fn leg_bits((axis, length): ([f64; 3], f64)) -> LegRec {
    (vec_bits(axis), length.to_bits())
}

fn leg_of_bits((axis, length): LegRec) -> ([f64; 3], f64) {
    (vec_of_bits(axis), f64::from_bits(length))
}

fn joint_way_rec(way: &datum_core::insertion::JointWay) -> JointWayRec {
    use datum_core::insertion::JointWay;
    match *way {
        JointWay::Turned {
            axis,
            origin,
            angle,
        } => JointWayRec::Turned(vec_bits(axis), vec_bits(origin), angle.to_bits()),
        JointWay::Parked { travel } => JointWayRec::Parked(travel.to_bits()),
    }
}

fn joint_way_of(r: JointWayRec) -> datum_core::insertion::JointWay {
    use datum_core::insertion::JointWay;
    match r {
        JointWayRec::Turned(axis, origin, angle) => JointWay::Turned {
            axis: vec_of_bits(axis),
            origin: vec_of_bits(origin),
            angle: f64::from_bits(angle),
        },
        JointWayRec::Parked(travel) => JointWay::Parked {
            travel: f64::from_bits(travel),
        },
    }
}

fn hardware_kind_rec(kind: datum_core::insertion::HardwareKind) -> HardwareKindRec {
    use datum_core::insertion::HardwareKind;
    let (screw, washer) = match kind {
        HardwareKind::Bolt { screw, washer } => (Some(screw), washer),
        HardwareKind::PanelNut => (None, None),
    };
    HardwareKindRec { screw, washer }
}

fn hardware_kind_of(r: HardwareKindRec) -> datum_core::insertion::HardwareKind {
    use datum_core::insertion::HardwareKind;
    match r.screw {
        Some(screw) => HardwareKind::Bolt {
            screw,
            washer: r.washer,
        },
        None => HardwareKind::PanelNut,
    }
}

fn chain_way_rec(way: &datum_core::ride_assembly::ChainWay) -> ChainWayRec {
    use datum_core::ride_assembly::ChainInto;
    let (links, threaded) = match &way.into {
        ChainInto::Lowered(links) => {
            let links = links
                .iter()
                .map(|l| (l.members.clone(), leg_bits((l.out, l.travel))));
            (links.collect(), None)
        }
        ChainInto::Threaded {
            entry,
            out,
            travel,
            window: (from, to),
        } => {
            let threaded = ThreadedChainRec {
                entry: entry.to_bits(),
                out: out.map(vec_bits),
                travel: travel.to_bits(),
                window: [from, to].map(|x| x.to_bits()),
            };
            (Vec::new(), Some(threaded))
        }
    };
    ChainWayRec {
        ride: way.ride,
        links,
        threaded,
    }
}

fn chain_way_of(r: ChainWayRec) -> datum_core::ride_assembly::ChainWay {
    use datum_core::ride_assembly::{ChainInto, ChainWay, LinkWay};
    let into = match r.threaded {
        Some(t) => ChainInto::Threaded {
            entry: f64::from_bits(t.entry),
            out: t.out.map(vec_of_bits),
            travel: f64::from_bits(t.travel),
            window: (f64::from_bits(t.window[0]), f64::from_bits(t.window[1])),
        },
        None => ChainInto::Lowered(
            r.links
                .into_iter()
                .map(|(members, leg)| {
                    let (out, travel) = leg_of_bits(leg);
                    LinkWay {
                        members,
                        out,
                        travel,
                    }
                })
                .collect(),
        ),
    };
    ChainWay { ride: r.ride, into }
}

fn rigid_path_rec(member: usize, path: &datum_core::insertion::RigidPath) -> RigidPathRec {
    RigidPathRec {
        member,
        pivot: vec_bits(path.pivot),
        threaded_lead: path.threaded_lead,
        joints: path
            .joints
            .iter()
            .map(|j| PathJointRec {
                members: j.members.clone(),
                connector: j.connector,
                angular: j.angular,
                axis: vec_bits(j.axis),
                origin: vec_bits(j.origin),
            })
            .collect(),
        poses: path
            .poses
            .iter()
            .map(|p| {
                (
                    vec_bits(p.offset),
                    vec_bits(p.rotation),
                    p.joints.map(f64::to_bits),
                )
            })
            .collect(),
    }
}

fn rigid_path_of(path: RigidPathRec) -> datum_core::insertion::RigidPath {
    datum_core::insertion::RigidPath {
        pivot: vec_of_bits(path.pivot),
        threaded_lead: path.threaded_lead,
        joints: path
            .joints
            .into_iter()
            .map(|j| datum_core::insertion::PathJoint {
                members: j.members,
                connector: j.connector,
                angular: j.angular,
                axis: vec_of_bits(j.axis),
                origin: vec_of_bits(j.origin),
            })
            .collect(),
        poses: path
            .poses
            .into_iter()
            .map(
                |(offset, rotation, joint)| datum_core::insertion::RigidWaypoint {
                    offset: vec_of_bits(offset),
                    rotation: vec_of_bits(rotation),
                    joints: joint.map(f64::from_bits),
                },
            )
            .collect(),
    }
}

fn line_rec(l: &ProofLine) -> LineRec {
    LineRec {
        status: status_code(l.status),
        margin: l.margin.map(f64::to_bits),
        detail: l.detail.clone(),
        code: l.code.to_string(),
        fix: l.fix.clone(),
    }
}

fn line_of(r: LineRec) -> Option<ProofLine> {
    Some(ProofLine {
        status: status_of(r.status)?,
        margin: r.margin.map(f64::from_bits),
        detail: r.detail,
        code: static_code(&r.code),
        fix: r.fix,
    })
}

fn diag_rec(d: &datum_core::Diagnostic) -> DiagRec {
    DiagRec {
        severity: match d.severity {
            datum_core::Severity::Error => 0,
            datum_core::Severity::Warning => 1,
            datum_core::Severity::Note => 2,
        },
        message: d.message.clone(),
        span: (d.span.start, d.span.end),
        labels: d
            .labels
            .iter()
            .map(|l| ((l.span.start, l.span.end), l.message.clone()))
            .collect(),
        code: d.code.clone(),
    }
}

fn diag_of(r: DiagRec) -> Option<datum_core::Diagnostic> {
    let severity = match r.severity {
        0 => datum_core::Severity::Error,
        1 => datum_core::Severity::Warning,
        2 => datum_core::Severity::Note,
        _ => return None,
    };
    Some(datum_core::Diagnostic {
        severity,
        message: r.message,
        span: datum_core::Span::new(r.span.0, r.span.1),
        labels: r
            .labels
            .into_iter()
            .map(|((a, b), m)| datum_core::diag::Label::new(datum_core::Span::new(a, b), m))
            .collect(),
        code: r.code,
    })
}

fn entry_of(key: &CacheKey, v: &Verdict) -> Entry {
    use datum_core::insertion::OrderOutcome;
    Entry {
        format: CACHE_FORMAT_VERSION,
        key: key.material.clone(),
        kernel: v
            .kernel
            .iter()
            .map(|k| KernelRec {
                connector: k.connector,
                intact: line_rec(&k.intact),
                attached: line_rec(&k.attached),
                cross_check: line_rec(&k.cross_check),
                free_bodies: line_rec(&k.free_bodies),
            })
            .collect(),
        orders: v
            .orders
            .iter()
            .map(|(scope, o)| OrderRec {
                scope: *scope,
                outcome: match o.outcome {
                    OrderOutcome::Ordered => 0,
                    OrderOutcome::Blocked => 1,
                    OrderOutcome::Indeterminate => 2,
                },
                order: o.order.clone(),
                blocked: o.blocked.clone(),
                detail: o.detail.clone(),
                chain_diagnostics: o.chain_diagnostics.iter().map(diag_rec).collect(),
                withdrawals: o.withdrawals.iter().map(|w| w.map(vec_bits)).collect(),
                maneuvers: o
                    .maneuvers
                    .iter()
                    .map(|m| ManeuverRec {
                        members: m.members.clone(),
                        axis: vec_bits(m.axis),
                        distance: m.distance.to_bits(),
                        after_removed: m.after_removed,
                        connector: m.connector,
                    })
                    .collect(),
                spring_steps: o
                    .spring_steps
                    .iter()
                    .map(|s| SpringStepRec {
                        action: match s.action {
                            datum_core::spring_mount::MountAction::CompressCoil => 0,
                            datum_core::spring_mount::MountAction::CompressDisc => 1,
                            datum_core::spring_mount::MountAction::CompressWave => 2,
                            datum_core::spring_mount::MountAction::SqueezeRing => 3,
                            datum_core::spring_mount::MountAction::HookOn => 4,
                            datum_core::spring_mount::MountAction::WindLegs => 5,
                            datum_core::spring_mount::MountAction::CompressPrintedCoil => 6,
                            datum_core::spring_mount::MountAction::FlexLeaf => 7,
                        },
                        site: s.site,
                        seat: s.seat,
                        closer: s.closer,
                        seat_origin: vec_bits(s.seat_origin),
                        approach: vec_bits(s.approach),
                        stroke: s.stroke.to_bits(),
                        hub_entry_angle: s.hub_entry_angle.map(f64::to_bits),
                        peak_force: s.peak_force.to_bits(),
                        guide_entries: s
                            .guide_entries
                            .iter()
                            .map(|&(c, d)| (c, d.to_bits()))
                            .collect(),
                        release_at_stop: s.release_at_stop.map(f64::to_bits),
                        held_until: s.held_until,
                    })
                    .collect(),
                subassemblies: o
                    .subassemblies
                    .iter()
                    .map(|g| (g.members.clone(), vec_bits(g.axis)))
                    .collect(),
                carries: o
                    .carries
                    .iter()
                    .map(|c| CarryRec {
                        closer: c.closer,
                        carriers: c.carriers.clone(),
                        stroke: c.stroke.to_bits(),
                        threads: c.threads.clone(),
                        carrier_groups: c.carrier_groups.clone(),
                        center_coils: c.center_coils,
                    })
                    .collect(),
                threadings: o
                    .threadings
                    .iter()
                    .map(|(&member, t)| ThreadingRec {
                        member,
                        connector: t.connector,
                        entry: t.entry.to_bits(),
                        seat: t.seat.to_bits(),
                        clear: t.clear.to_bits(),
                        samples: t.samples,
                        with: t.with.clone(),
                        along: t.along.clone(),
                    })
                    .collect(),
                mounting_pose: o.mounting_pose.as_ref().map(|p| MountingPoseRec {
                    emitted: p.emitted,
                    joint: p.joint,
                    at: p.at.to_bits(),
                    to: p.to.to_bits(),
                    member: p.member,
                    direction: vec_bits(p.direction),
                    redrawn: p.redrawn.clone(),
                }),
                rigid_paths: o
                    .rigid_paths
                    .iter()
                    .map(|(&member, path)| rigid_path_rec(member, path))
                    .collect(),
                fastener_paths: o
                    .fastener_paths
                    .iter()
                    .map(|(&member, path)| FastenerPathRec {
                        member,
                        pivot: vec_bits(path.pivot),
                        axis: vec_bits(path.axis),
                        poses: path
                            .poses
                            .iter()
                            .map(|p| (vec_bits(p.offset), p.angle.to_bits()))
                            .collect(),
                    })
                    .collect(),
                withdrawal_pre: o.withdrawal_pre.iter().map(|w| w.map(leg_bits)).collect(),
                hardware: o
                    .hardware
                    .iter()
                    .map(|h| HardwareRec {
                        connector: h.connector,
                        kind: hardware_kind_rec(h.kind),
                        members: h.members,
                        after: h.after,
                        bench: h.bench,
                        displaced: h.displaced,
                        legs: h.legs.iter().copied().map(leg_bits).collect(),
                        engaged: h.engaged.to_bits(),
                        turning: h.turning.to_bits(),
                        path: h.path.as_ref().map(|p| rigid_path_rec(0, p)),
                    })
                    .collect(),
                stuck_hardware: o
                    .stuck_hardware
                    .iter()
                    .map(|h| StuckHardwareRec {
                        connector: h.connector,
                        kind: hardware_kind_rec(h.kind),
                        blocker: h.blocker,
                        why: h.why.clone(),
                    })
                    .collect(),
                chain_ways: o.chain_ways.iter().map(chain_way_rec).collect(),
                joint_ways: o
                    .joint_ways
                    .iter()
                    .map(|(&m, way)| (m, joint_way_rec(way)))
                    .collect(),
            })
            .collect(),
        motion: None,
    }
}

fn motion_entry(key: &CacheKey, v: &MotionVerdict) -> Entry {
    Entry {
        format: CACHE_FORMAT_VERSION,
        key: key.material.clone(),
        kernel: Vec::new(),
        orders: Vec::new(),
        motion: Some(MotionRec {
            status: status_code(v.status),
            shared_margin: v.shared_margin.to_bits(),
            report: v.report.clone(),
            diagnostics: v.diagnostics.iter().map(diag_rec).collect(),
        }),
    }
}

fn motion_of(e: Entry) -> Option<MotionVerdict> {
    let m = e.motion?;
    let mut diagnostics = Vec::with_capacity(m.diagnostics.len());
    for d in m.diagnostics {
        diagnostics.push(diag_of(d)?);
    }
    Some(MotionVerdict {
        status: status_of(m.status)?,
        shared_margin: f64::from_bits(m.shared_margin),
        report: m.report,
        diagnostics,
    })
}

fn verdict_of(e: Entry) -> Option<Verdict> {
    use datum_core::insertion::{InsertionOrder, Maneuver, OrderOutcome};
    let mut kernel = Vec::with_capacity(e.kernel.len());
    for k in e.kernel {
        kernel.push(KernelProof {
            connector: k.connector,
            intact: line_of(k.intact)?,
            attached: line_of(k.attached)?,
            cross_check: line_of(k.cross_check)?,
            free_bodies: line_of(k.free_bodies)?,
        });
    }
    let mut orders = Vec::with_capacity(e.orders.len());
    for o in e.orders {
        // A path's poses carry a coordinate for each of its joints.
        if o.rigid_paths
            .iter()
            .chain(o.hardware.iter().filter_map(|h| h.path.as_ref()))
            .any(|p| p.joints.len() > datum_core::insertion::MAX_PATH_JOINTS)
        {
            return None;
        }
        let outcome = match o.outcome {
            0 => OrderOutcome::Ordered,
            1 => OrderOutcome::Blocked,
            2 => OrderOutcome::Indeterminate,
            _ => return None,
        };
        let mut chain_diagnostics = Vec::with_capacity(o.chain_diagnostics.len());
        for d in o.chain_diagnostics {
            chain_diagnostics.push(diag_of(d)?);
        }
        orders.push((
            o.scope,
            InsertionOrder {
                outcome,
                order: o.order,
                blocked: o.blocked,
                detail: o.detail,
                chain_diagnostics,
                withdrawals: o
                    .withdrawals
                    .into_iter()
                    .map(|w| w.map(vec_of_bits))
                    .collect(),
                maneuvers: o
                    .maneuvers
                    .into_iter()
                    .map(|m| Maneuver {
                        members: m.members,
                        axis: vec_of_bits(m.axis),
                        distance: f64::from_bits(m.distance),
                        after_removed: m.after_removed,
                        connector: m.connector,
                    })
                    .collect(),
                spring_steps: o
                    .spring_steps
                    .into_iter()
                    .map(|s| datum_core::spring_mount::SpringStep {
                        action: match s.action {
                            1 => datum_core::spring_mount::MountAction::CompressDisc,
                            2 => datum_core::spring_mount::MountAction::CompressWave,
                            3 => datum_core::spring_mount::MountAction::SqueezeRing,
                            4 => datum_core::spring_mount::MountAction::HookOn,
                            5 => datum_core::spring_mount::MountAction::WindLegs,
                            6 => datum_core::spring_mount::MountAction::CompressPrintedCoil,
                            7 => datum_core::spring_mount::MountAction::FlexLeaf,
                            _ => datum_core::spring_mount::MountAction::CompressCoil,
                        },
                        site: s.site,
                        seat: s.seat,
                        closer: s.closer,
                        seat_origin: vec_of_bits(s.seat_origin),
                        approach: vec_of_bits(s.approach),
                        stroke: f64::from_bits(s.stroke),
                        hub_entry_angle: s.hub_entry_angle.map(f64::from_bits),
                        peak_force: f64::from_bits(s.peak_force),
                        guide_entries: s
                            .guide_entries
                            .into_iter()
                            .map(|(c, d)| (c, f64::from_bits(d)))
                            .collect(),
                        release_at_stop: s.release_at_stop.map(f64::from_bits),
                        held_until: s.held_until,
                    })
                    .collect(),
                subassemblies: o
                    .subassemblies
                    .into_iter()
                    .map(|(members, axis)| datum_core::insertion::Subassembly {
                        members,
                        axis: vec_of_bits(axis),
                    })
                    .collect(),
                carries: o
                    .carries
                    .into_iter()
                    .map(|c| datum_core::insertion::Carry {
                        closer: c.closer,
                        carriers: c.carriers,
                        stroke: f64::from_bits(c.stroke),
                        threads: c.threads,
                        carrier_groups: c.carrier_groups,
                        center_coils: c.center_coils,
                    })
                    .collect(),
                threadings: o
                    .threadings
                    .into_iter()
                    .map(|t| {
                        (
                            t.member,
                            datum_core::insertion::threading::Threading {
                                connector: t.connector,
                                entry: f64::from_bits(t.entry),
                                seat: f64::from_bits(t.seat),
                                clear: f64::from_bits(t.clear),
                                samples: t.samples,
                                with: t.with,
                                along: t.along,
                            },
                        )
                    })
                    .collect(),
                mounting_pose: o
                    .mounting_pose
                    .map(|p| datum_core::mounting_pose::MountingPose {
                        emitted: p.emitted,
                        joint: p.joint,
                        at: f64::from_bits(p.at),
                        to: f64::from_bits(p.to),
                        member: p.member,
                        direction: vec_of_bits(p.direction),
                        redrawn: p.redrawn,
                    }),
                rigid_paths: o
                    .rigid_paths
                    .into_iter()
                    .map(|path| (path.member, rigid_path_of(path)))
                    .collect(),
                fastener_paths: o
                    .fastener_paths
                    .into_iter()
                    .map(|path| {
                        (
                            path.member,
                            datum_core::insertion::FastenerPath {
                                pivot: vec_of_bits(path.pivot),
                                axis: vec_of_bits(path.axis),
                                poses: path
                                    .poses
                                    .into_iter()
                                    .map(|(offset, angle)| datum_core::insertion::FastenerPose {
                                        offset: vec_of_bits(offset),
                                        angle: f64::from_bits(angle),
                                    })
                                    .collect(),
                            },
                        )
                    })
                    .collect(),
                withdrawal_pre: o
                    .withdrawal_pre
                    .into_iter()
                    .map(|w| w.map(leg_of_bits))
                    .collect(),
                hardware: o
                    .hardware
                    .into_iter()
                    .map(|h| datum_core::insertion::HardwareStep {
                        connector: h.connector,
                        kind: hardware_kind_of(h.kind),
                        members: h.members,
                        after: h.after,
                        bench: h.bench,
                        displaced: h.displaced,
                        legs: h.legs.into_iter().map(leg_of_bits).collect(),
                        engaged: f64::from_bits(h.engaged),
                        turning: f64::from_bits(h.turning),
                        path: h.path.map(rigid_path_of),
                    })
                    .collect(),
                stuck_hardware: o
                    .stuck_hardware
                    .into_iter()
                    .map(|h| datum_core::insertion::StuckHardware {
                        connector: h.connector,
                        kind: hardware_kind_of(h.kind),
                        blocker: h.blocker,
                        why: h.why,
                    })
                    .collect(),
                chain_ways: o.chain_ways.into_iter().map(chain_way_of).collect(),
                joint_ways: o
                    .joint_ways
                    .into_iter()
                    .map(|(m, way)| (m, joint_way_of(way)))
                    .collect(),
            },
        ));
    }
    Some(Verdict { kernel, orders })
}

impl GateCache {
    /// The cache from the environment: `DATUM_GATE_CACHE` when set (`off` / empty
    /// disables it), else the user cache directory; capped at `DATUM_GATE_CACHE_MAX_MB`
    /// MiB (default 256; an unparsable value keeps the default). `None` = no cache.
    pub fn from_env() -> Option<GateCache> {
        let dir = match std::env::var_os("DATUM_GATE_CACHE") {
            Some(v) if v.is_empty() || v == "off" => return None,
            Some(v) => PathBuf::from(v),
            None => default_dir()?,
        };
        let max_bytes = std::env::var("DATUM_GATE_CACHE_MAX_MB")
            .ok()
            .and_then(|v| v.trim().parse::<u64>().ok())
            .map(|mb| mb.saturating_mul(1024 * 1024))
            .unwrap_or(DEFAULT_CACHE_MAX_BYTES);
        Some(GateCache { dir, max_bytes })
    }

    fn path(&self, key: &CacheKey) -> PathBuf {
        self.dir.join(format!("{}.json", key.hex))
    }

    /// The file of a [`crate::verdict_cache`] entry (its own extension).
    fn blob_path(&self, hex: &str) -> PathBuf {
        self.dir.join(format!("{hex}.{BLOB_EXTENSION}"))
    }

    /// The bytes of the [`crate::verdict_cache`] entry `hex`, or `None` when there is none
    /// (or it cannot be read). A hit refreshes the entry's modification time (LRU; best
    /// effort). The caller checks the content (its key material and its checksum).
    pub(crate) fn load_blob(&self, hex: &str) -> Option<Vec<u8>> {
        let path = self.blob_path(hex);
        let bytes = std::fs::read(&path).ok()?;
        if let Ok(f) = std::fs::File::options().write(true).open(&path) {
            let _ = f.set_modified(SystemTime::now());
        }
        Some(bytes)
    }

    /// Store the [`crate::verdict_cache`] entry `hex`: atomic, then the least recently used
    /// entries evicted down to the cap, as [`Self::store`].
    pub(crate) fn store_blob(&self, hex: &str, bytes: &[u8]) -> Result<(), String> {
        self.store_bytes(&self.blob_path(hex), bytes)
    }

    /// The verdict stored under `key`, or `None` on a miss / unreadable / corrupt /
    /// foreign entry. A hit refreshes the entry's modification time (LRU; best effort).
    pub fn load(&self, key: &CacheKey) -> Option<Verdict> {
        self.load_entry(key).and_then(verdict_of)
    }

    /// The motion verdict stored under `key` ([`motion_key`]), as [`Self::load`].
    pub fn load_motion(&self, key: &CacheKey) -> Option<MotionVerdict> {
        self.load_entry(key).and_then(motion_of)
    }

    fn load_entry(&self, key: &CacheKey) -> Option<Entry> {
        key.imported.as_ref().ok()?;
        let path = self.path(key);
        let bytes = std::fs::read(&path).ok()?;
        let entry: Entry = serde_json::from_slice(&bytes).ok()?;
        if entry.format != CACHE_FORMAT_VERSION || entry.key != key.material {
            return None;
        }
        if let Ok(f) = std::fs::File::options().write(true).open(&path) {
            let _ = f.set_modified(SystemTime::now());
        }
        Some(entry)
    }

    /// Store a motion verdict under `key` ([`motion_key`]), as [`Self::store`].
    pub fn store_motion(&self, key: &CacheKey, verdict: &MotionVerdict) -> Result<(), String> {
        self.store_entry(key, &motion_entry(key, verdict))
    }

    /// Store `verdict` under `key`, then evict least recently used entries down to the
    /// cap. Atomic (a unique temporary file renamed into place); `Err` is the reason a
    /// store failed (best effort: the caller notes it).
    pub fn store(&self, key: &CacheKey, verdict: &Verdict) -> Result<(), String> {
        self.store_entry(key, &entry_of(key, verdict))
    }

    fn store_entry(&self, key: &CacheKey, entry: &Entry) -> Result<(), String> {
        if let Some(path) = changed_asset(key.imported.as_ref()?) {
            return Err(format!("the imported `{path}` changed during the run"));
        }
        let bytes = serde_json::to_vec(entry).map_err(|e| format!("encode the entry: {e}"))?;
        self.store_bytes(&self.path(key), &bytes)
    }

    /// Write `bytes` to `dst` atomically (a uniquely named temporary file in the directory,
    /// renamed into place), then evict least recently used entries down to the cap.
    fn store_bytes(&self, dst: &Path, bytes: &[u8]) -> Result<(), String> {
        if bytes.len() as u64 > self.max_bytes {
            return Err(format!(
                "the entry ({} bytes) is larger than the cache cap ({} bytes); not stored",
                bytes.len(),
                self.max_bytes
            ));
        }
        std::fs::create_dir_all(&self.dir)
            .map_err(|e| format!("create {}: {e}", self.dir.display()))?;
        let mut tmp = tempfile::Builder::new()
            .prefix(".tmp-")
            .suffix(".part")
            .tempfile_in(&self.dir)
            .map_err(|e| format!("create a temporary file in {}: {e}", self.dir.display()))?;
        tmp.write_all(bytes)
            .and_then(|()| tmp.flush())
            .map_err(|e| format!("write {}: {e}", tmp.path().display()))?;
        tmp.persist(dst)
            .map_err(|e| format!("rename into {}: {}", dst.display(), e.error))?;
        self.evict(dst)
            .map_err(|e| format!("evict in {}: {e}", self.dir.display()))
    }

    /// `(modified, file name, size, path)` of every entry, oldest first (ties by name). Only
    /// the cache's own files ([`is_entry_name`], regular files): a configured directory may
    /// hold others, which eviction never deletes.
    fn entries(&self) -> Vec<(SystemTime, String, u64, PathBuf)> {
        let Ok(rd) = std::fs::read_dir(&self.dir) else {
            return Vec::new();
        };
        let mut out: Vec<(SystemTime, String, u64, PathBuf)> = rd
            .filter_map(Result::ok)
            .filter_map(|d| {
                let path = d.path();
                let name = path.file_name()?.to_str()?.to_string();
                if !is_entry_name(&name) {
                    return None;
                }
                let meta = d.metadata().ok()?;
                if !meta.is_file() {
                    return None;
                }
                let modified = meta.modified().unwrap_or(SystemTime::UNIX_EPOCH);
                Some((modified, name, meta.len(), path))
            })
            .collect();
        out.sort();
        out
    }

    /// Delete the least recently used entries (never `keep`) until the total fits. A file
    /// with an entry's name that does not hold one ([`holds_entry`]: another tool's, in a
    /// configured directory) is never deleted and, once seen, no longer counted.
    fn evict(&self, keep: &Path) -> std::io::Result<()> {
        let entries = self.entries();
        let mut total: u64 = entries.iter().map(|e| e.2).sum();
        for (_, name, size, path) in &entries {
            if total <= self.max_bytes {
                break;
            }
            if path == keep {
                continue;
            }
            if !holds_entry(path, name) {
                total = total.saturating_sub(*size);
                continue;
            }
            match std::fs::remove_file(path) {
                Ok(()) => total = total.saturating_sub(*size),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                    total = total.saturating_sub(*size)
                }
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }
}

/// Whether `name` is the file name of a cache entry: its key (64 lowercase hex digits, a
/// SHA-256) with the gate's `.json` or a [`crate::verdict_cache`] entry's [`BLOB_EXTENSION`].
fn is_entry_name(name: &str) -> bool {
    name.split_once('.').is_some_and(|(stem, ext)| {
        (ext == "json" || ext == BLOB_EXTENSION)
            && stem.len() == 64
            && stem.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
    })
}

/// Whether the file `path`, named `name` ([`is_entry_name`]), holds what this cache writes —
/// read from its first bytes only: a [`crate::verdict_cache`] entry's magic, or a gate
/// entry's opening JSON (its format, then its key material naming the datum version). A
/// configured directory's other files of such a name are never evicted.
fn holds_entry(path: &Path, name: &str) -> bool {
    use std::io::Read;
    let mut head = Vec::with_capacity(256);
    let Ok(file) = std::fs::File::open(path) else {
        return false;
    };
    if file.take(256).read_to_end(&mut head).is_err() {
        return false;
    }
    if name.ends_with(&format!(".{BLOB_EXTENSION}")) {
        return head.starts_with(crate::verdict_cache::MAGIC);
    }
    const MATERIAL: &[u8] = br#"\"datum_version\":\""#;
    head.starts_with(br#"{"format":"#) && head.windows(MATERIAL.len()).any(|w| w == MATERIAL)
}

/// `$XDG_CACHE_HOME/datum/gate`, else `$HOME/.cache/datum/gate`; `None` when neither
/// variable is set.
fn default_dir() -> Option<PathBuf> {
    if let Some(x) = std::env::var_os("XDG_CACHE_HOME").filter(|v| !v.is_empty()) {
        return Some(PathBuf::from(x).join("datum").join("gate"));
    }
    std::env::var_os("HOME")
        .filter(|v| !v.is_empty())
        .map(|h| PathBuf::from(h).join(".cache").join("datum").join("gate"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn design(src: &str) -> Design {
        let r = datum_core::pipeline::compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        r.design.expect("a design")
    }

    #[test]
    fn the_source_hash_is_a_sha256_and_part_of_every_key() {
        assert_eq!(SOURCE_HASH.len(), 64);
        assert!(SOURCE_HASH.chars().all(|c| c.is_ascii_hexdigit()));
        let d = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let k = cache_key(&d, &[], "7.9.1");
        assert!(k.material.contains(SOURCE_HASH), "{}", k.material);
        // A different compiler-source hash is a different key (the hash of the material).
        let other = k.material.replace(SOURCE_HASH, &"0".repeat(64));
        assert_ne!(sha_hex(other.as_bytes()), k.hex);
    }

    #[test]
    fn the_key_covers_the_ir_roots_kernel_and_manufacturing() {
        let a = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let b = design("fn main() { process fdm; emit box(1mm, 1mm, 2mm); }");
        let k = cache_key(&a, &[], "7.9.1");
        assert_eq!(k, cache_key(&a, &[], "7.9.1"), "deterministic");
        assert_ne!(
            k.hex,
            cache_key(&b, &[], "7.9.1").hex,
            "any IR change misses"
        );
        assert_ne!(k.hex, cache_key(&a, &[ShapeId(0)], "7.9.1").hex, "roots");
        assert_ne!(k.hex, cache_key(&a, &[], "7.9.0").hex, "kernel version");
        // A manufacturing-only change `Debug` does not render (a pre-W2 process).
        let c = design("fn main() { process sla; emit box(1mm, 1mm, 1mm); }");
        assert_ne!(k.hex, cache_key(&c, &[], "7.9.1").hex, "process");
    }

    // Value: protects=a same-length rename of a `union(...)` member or of an `assembly(..xs)`
    // spread misses the gate cache (the cached order detail / chain diagnostics name members by
    // `union_names` / `spread_names`, which the IR's `Debug` omits); fails_when=the key hashes
    // only the `Debug` rendering (a warm cache prints the OLD names); why_new=both tables are new
    // on this branch and no test renamed a member; seam=none; no_claim=the CLI's cache-hit path
    #[test]
    fn a_renamed_member_misses() {
        for (src, from, to) in [
            (
                "fn main() { process fdm; let ab = box(1mm, 1mm, 1mm); let cd = move(box(1mm, 1mm, 1mm), 5mm, 0mm, 0mm); emit union(ab, cd); }",
                "ab",
                "xy",
            ),
            (
                "fn main() { process fdm; let base = box(9mm, 9mm, 1mm); let pins = [move(box(1mm, 1mm, 1mm), 2mm * i, 0mm, 1mm) for i in 0..2]; emit assembly(base, ..pins); }",
                "pins",
                "bars",
            ),
        ] {
            let a = design(src);
            let b = design(&src.replace(from, to));
            assert_eq!(format!("{a:?}"), format!("{b:?}"), "the rename is invisible to `Debug`: {src}");
            assert_ne!(
                (&a.union_names, &a.spread_names),
                (&b.union_names, &b.spread_names),
                "{src}"
            );
            assert_ne!(cache_key(&a, &[], "7.9.1").hex, cache_key(&b, &[], "7.9.1").hex, "{src}");
        }
    }

    // Value: protects=switching the lowering memo or the geometry cache off changes the gate
    // key (a run with it off computes instead of reusing a verdict stored with it on);
    // fails_when=`DATUM_LOWERING_MEMO` / `DATUM_GEOM_CACHE` leave `SWITCHES`; why_new=both
    // switches were added after the key; seam=none; no_claim=-
    #[test]
    fn every_memo_and_cache_switch_is_part_of_the_key() {
        for v in [
            "DATUM_LOWERING_MEMO",
            "DATUM_GEOM_CACHE",
            "DATUM_GEOM_MEMO",
            "DATUM_JOINT_MEMO",
            "DATUM_PARALLEL_LOWERING",
            "DATUM_SHARED_MESHES",
        ] {
            assert!(SWITCHES.contains(&v), "{v}");
        }
        let d = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let k = cache_key(&d, &[], "7.9.1");
        for v in ["DATUM_LOWERING_MEMO", "DATUM_GEOM_CACHE"] {
            assert!(
                k.material.contains(&format!("\"{v}\"")),
                "{v} in {}",
                k.material
            );
        }
    }

    #[test]
    fn spring_spec_and_application_are_part_of_the_key() {
        let d = design(include_str!("../../../examples/compression_spring.datum"));
        let key = cache_key(&d, &[], "7.9.2");
        assert!(!d.springs.is_empty() && !d.spring_sites.is_empty());
        let mut changed = d.clone();
        changed.springs.clear();
        assert_ne!(key, cache_key(&changed, &[], "7.9.2"));
        let mut changed = d;
        changed.spring_sites.clear();
        assert_ne!(key, cache_key(&changed, &[], "7.9.2"));
    }

    // Value: protects=a cached insertion order keeps its withdrawals, maneuvers and L-path
    // legs BIT-EXACTLY, NaN / infinity included (the mounting instructions are written from
    // them); fails_when=a field is dropped on store or load, or stored as a plain JSON number
    // (serde_json without `float_roundtrip` reads 39.430133835633676 back 1 ULP off, writes
    // NaN / infinity as null), so a warm-cache `datum assembly` differs from a cold one;
    // why_new=the round trip only covered values serde_json happens to read back exactly;
    // seam=none; no_claim=the CLI's cache-hit path (unit round trip only)
    #[test]
    fn gland_swell_and_ring_stock_are_part_of_the_key() {
        let source = include_str!("../../../examples/spring_o_ring.datum");
        let original = cache_key(&design(source), &[], "7.9.2");
        for changed in [
            source.replace("width, 0.20", "width, 0.10"),
            source.replace("o_ring(20mm, 2mm)", "o_ring(20mm, 2.01mm)"),
        ] {
            assert_ne!(original, cache_key(&design(&changed), &[], "7.9.2"));
        }
    }

    #[test]
    fn stop_and_load_declarations_are_part_of_the_key() {
        let d = design(include_str!("../../../examples/spring_plunger.datum"));
        let key = cache_key(&d, &[], "7.9.2");
        assert!(!d.spring_stops.is_empty() && !d.applied_loads.is_empty());
        let mut changed = d.clone();
        changed.spring_stops.clear();
        assert_ne!(key, cache_key(&changed, &[], "7.9.2"));
        let mut changed = d;
        changed.applied_loads.clear();
        assert_ne!(key, cache_key(&changed, &[], "7.9.2"));
    }

    #[test]
    fn a_verdict_round_trips_bit_exactly() {
        use datum_core::insertion::{InsertionOrder, Maneuver, OrderOutcome};
        let line = |s: Status, m: Option<f64>, code: &'static str| ProofLine {
            status: s,
            margin: m,
            detail: "d".into(),
            code,
            fix: "f".into(),
        };
        // 17 significant digits that serde_json's default parser reads back 1 ULP off
        let tight = f64::from_bits(0x4043_b70e_a022_798f);
        assert_eq!(tight.to_string(), "39.430133835633676");
        let v = Verdict {
            kernel: vec![KernelProof {
                connector: 3,
                intact: line(Status::Pass, Some(0.1 + 0.2), ""),
                attached: line(Status::Fail, Some(f64::INFINITY), "E0741"),
                cross_check: line(Status::Indeterminate, None, ""),
                free_bodies: line(Status::Pass, Some(-0.0), ""),
            }],
            orders: vec![(
                1,
                InsertionOrder {
                    outcome: OrderOutcome::Blocked,
                    order: vec![0, 2],
                    blocked: vec![1],
                    detail: "x".into(),
                    chain_diagnostics: vec![datum_core::Diagnostic::error(
                        "m",
                        datum_core::Span::new(1, 4),
                    )
                    .with_code("E0763")],
                    withdrawals: vec![
                        None,
                        Some([0.0, 0.0, -1.0]),
                        Some([0.1 + 0.2, -0.5, tight]),
                        Some([f64::NAN, f64::INFINITY, f64::NEG_INFINITY]),
                    ],
                    maneuvers: vec![
                        Maneuver {
                            members: vec![1, 2],
                            axis: [0.0, 0.0, 1.0],
                            distance: 2.5,
                            after_removed: 1,
                            connector: 7,
                        },
                        Maneuver {
                            members: vec![0],
                            axis: [tight, -0.0, f64::NAN],
                            distance: tight,
                            after_removed: 0,
                            connector: 2,
                        },
                    ],
                    spring_steps: vec![datum_core::spring_mount::SpringStep {
                        action: datum_core::spring_mount::MountAction::CompressCoil,
                        site: 2,
                        seat: 1,
                        closer: 0,
                        seat_origin: [tight, -0.0, 0.0],
                        approach: [-1.0, 0.0, 0.0],
                        hub_entry_angle: None,
                        stroke: 6.0,
                        peak_force: tight,
                        guide_entries: vec![(3, tight)],
                        release_at_stop: Some(tight),
                        held_until: Some(3),
                    }],
                    subassemblies: vec![datum_core::insertion::Subassembly {
                        members: vec![1, 3],
                        axis: [0.0, tight, -1.0],
                    }],
                    carries: vec![datum_core::insertion::Carry {
                        closer: 1,
                        carriers: vec![2, 3],
                        stroke: tight,
                        threads: vec![(2, 0), (3, 1)],
                        carrier_groups: vec![vec![2, 4], vec![3]],
                        center_coils: true,
                    }],
                    mounting_pose: Some(datum_core::mounting_pose::MountingPose {
                        emitted: Some(1),
                        joint: 4,
                        at: -0.0,
                        to: tight,
                        member: 2,
                        direction: [0.0, tight, -1.0],
                        redrawn: vec![5],
                    }),
                    threadings: std::collections::BTreeMap::from([(
                        1, // (the base of the group above: threaded in as one unit)
                        datum_core::insertion::threading::Threading {
                            connector: 2,
                            entry: 0.0,
                            seat: tight,
                            clear: tight,
                            samples: 400,
                            with: vec![5],
                            along: vec![2, 5],
                        },
                    )]),
                    hardware: vec![
                        datum_core::insertion::HardwareStep {
                            connector: 5,
                            kind: datum_core::insertion::HardwareKind::Bolt {
                                screw: 3,
                                washer: Some(4),
                            },
                            members: [0, 2],
                            after: 2,
                            bench: true,
                            displaced: 1,
                            legs: vec![([0.0, tight, -0.0], tight), ([1.0, 0.0, 0.0], f64::NAN)],
                            engaged: tight,
                            turning: 2.0 * tight,
                            path: Some(datum_core::insertion::RigidPath {
                                pivot: [tight, 0.0, 1.0],
                                threaded_lead: true,
                                joints: Vec::new(),
                                poses: vec![datum_core::insertion::RigidWaypoint {
                                    offset: [0.0, tight, 0.0],
                                    rotation: [-0.0, 0.0, tight],
                                    joints: [0.0, 0.0],
                                }],
                            }),
                        },
                        datum_core::insertion::HardwareStep {
                            connector: 6,
                            kind: datum_core::insertion::HardwareKind::PanelNut,
                            members: [2, 1],
                            after: 3,
                            bench: false,
                            displaced: 0,
                            legs: vec![([0.0, 0.0, -1.0], 2.0)],
                            engaged: 0.1 + 0.2,
                            turning: 0.7 + 0.1,
                            path: None,
                        },
                    ],
                    stuck_hardware: vec![datum_core::insertion::StuckHardware {
                        connector: 7,
                        kind: datum_core::insertion::HardwareKind::Bolt {
                            screw: 1,
                            washer: None,
                        },
                        blocker: Some(2),
                        why: "in the way".into(),
                    }],
                    joint_ways: std::collections::BTreeMap::from([
                        (
                            1,
                            datum_core::insertion::JointWay::Turned {
                                axis: [0.0, -0.0, tight],
                                origin: [tight, 1.0, 2.0],
                                angle: -tight,
                            },
                        ),
                        (3, datum_core::insertion::JointWay::Parked { travel: tight }),
                    ]),
                    chain_ways: vec![
                        datum_core::ride_assembly::ChainWay {
                            ride: 0,
                            into: datum_core::ride_assembly::ChainInto::Lowered(vec![
                                datum_core::ride_assembly::LinkWay {
                                    members: vec![1, 4],
                                    out: [0.0, tight, 1.0],
                                    travel: tight,
                                },
                            ]),
                        },
                        datum_core::ride_assembly::ChainWay {
                            ride: 1,
                            into: datum_core::ride_assembly::ChainInto::Threaded {
                                entry: tight,
                                out: Some([-0.0, 1.0, tight]),
                                travel: 0.1 + 0.2,
                                window: (tight, -tight),
                            },
                        },
                    ],
                    rigid_paths: std::collections::BTreeMap::from([(
                        1,
                        datum_core::insertion::RigidPath {
                            pivot: [0.0, tight, 3.0],
                            threaded_lead: false,
                            joints: vec![datum_core::insertion::PathJoint {
                                members: vec![4],
                                connector: 1,
                                angular: true,
                                axis: [0.0, 0.0, 1.0],
                                origin: [2.0, 5.0, 0.0],
                            }],
                            poses: vec![datum_core::insertion::RigidWaypoint {
                                offset: [1.0, 0.0, 0.0],
                                rotation: [0.0, tight, 0.0],
                                joints: [0.25, 0.0],
                            }],
                        },
                    )]),
                    fastener_paths: std::collections::BTreeMap::from([(
                        2,
                        datum_core::insertion::FastenerPath {
                            pivot: [0.0, tight, 0.0],
                            axis: [0.0, 0.0, 1.0],
                            poses: vec![datum_core::insertion::FastenerPose {
                                offset: [0.0, 10.0, 0.0],
                                angle: 0.25,
                            }],
                        },
                    )]),
                    withdrawal_pre: vec![
                        None,
                        Some(([0.0, 1.0, 0.0], 16.5)),
                        Some(([tight, 0.0, 0.0], f64::NAN)),
                        Some(([0.0, 0.0, 1.0], tight)),
                    ],
                },
            )],
        };
        let d = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let key = cache_key(&d, &[], "7.9.1");
        let json = serde_json::to_vec(&entry_of(&key, &v)).unwrap();
        let back = verdict_of(serde_json::from_slice(&json).unwrap()).unwrap();
        assert_eq!(back.orders[0].1.spring_steps, v.orders[0].1.spring_steps);
        assert_eq!(
            back.orders[0].1.fastener_paths,
            v.orders[0].1.fastener_paths
        );
        assert_eq!(back.orders[0].1.rigid_paths, v.orders[0].1.rigid_paths);
        assert_eq!(back.orders[0].1.mounting_pose, v.orders[0].1.mounting_pose);
        // A path with more joints than its poses have coordinates is no entry.
        let mut damaged: Entry = serde_json::from_slice(&json).unwrap();
        let joints = &mut damaged.orders[0].rigid_paths[0].joints;
        while joints.len() <= datum_core::insertion::MAX_PATH_JOINTS {
            joints.push(PathJointRec {
                members: vec![1],
                connector: 1,
                angular: false,
                axis: [0; 3],
                origin: [0; 3],
            });
        }
        assert!(verdict_of(damaged).is_none());
        // NaN != NaN, so compare every float bit for bit
        let bits = |o: &InsertionOrder| {
            let w: Vec<Option<[u64; 3]>> = o
                .withdrawals
                .iter()
                .map(|w| w.map(|a| a.map(f64::to_bits)))
                .collect();
            let m: Vec<([u64; 3], u64)> = o
                .maneuvers
                .iter()
                .map(|m| (m.axis.map(f64::to_bits), m.distance.to_bits()))
                .collect();
            let p: Vec<Option<([u64; 3], u64)>> = o
                .withdrawal_pre
                .iter()
                .map(|w| w.map(|(a, l)| (a.map(f64::to_bits), l.to_bits())))
                .collect();
            (w, m, p)
        };
        assert_eq!(bits(&back.orders[0].1), bits(&v.orders[0].1));
        assert_eq!(format!("{back:?}"), format!("{v:?}"));
        assert_eq!(back.kernel, v.kernel);
        assert_eq!(
            back.kernel[0].intact.margin.map(f64::to_bits),
            Some((0.1f64 + 0.2).to_bits())
        );
    }

    // Value: protects=an entry written before the order knew its hardware is not read as an
    // order without hardware; fails_when=the format number stays or is not looked at;
    // why_new=the stored order has new fields, and an old entry has none of them; seam=the
    // entry's own `format` field rewritten; no_claim=a migration of old entries.
    #[test]
    fn an_entry_of_the_format_before_the_hardware_is_a_miss() {
        let dir = tempfile::tempdir().unwrap();
        let cache = GateCache {
            dir: dir.path().to_path_buf(),
            max_bytes: DEFAULT_CACHE_MAX_BYTES,
        };
        let d = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let key = cache_key(&d, &[], "7.9.1");
        let verdict = Verdict {
            kernel: Vec::new(),
            orders: vec![(0, datum_core::insertion::InsertionOrder::default())],
        };
        cache.store(&key, &verdict).unwrap();
        assert!(cache.load(&key).is_some());
        let path = cache.path(&key);
        let text = std::fs::read_to_string(&path).unwrap();
        let old = text.replacen(
            &format!("\"format\":{CACHE_FORMAT_VERSION}"),
            "\"format\":6",
            1,
        );
        assert_ne!(text, old, "the entry names its format");
        std::fs::write(&path, old).unwrap();
        assert!(cache.load(&key).is_none());
    }

    /// A ride's motion verdict has its own key (never a joint verdict's) and round-trips
    /// bit-exactly — the margin, the report and the diagnostics.
    #[test]
    fn a_motion_verdict_has_its_own_key_and_round_trips() {
        let d = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let (jk, mk) = (cache_key(&d, &[], "7.9.1"), motion_key(&d, &[], "7.9.1"));
        assert_ne!(jk, mk);
        let v = MotionVerdict {
            status: Status::Indeterminate,
            shared_margin: 0.1 + 0.2,
            report: "MOTION: ride #0 — …\n".into(),
            diagnostics: vec![
                datum_core::Diagnostic::warning("w", datum_core::Span::new(2, 5))
                    .with_code("W0750"),
            ],
        };
        let json = serde_json::to_vec(&motion_entry(&mk, &v)).unwrap();
        let back = motion_of(serde_json::from_slice(&json).unwrap()).unwrap();
        assert_eq!(back, v);
        assert_eq!(back.shared_margin.to_bits(), (0.1f64 + 0.2).to_bits());
        // A joint entry carries no motion verdict.
        let j = Verdict {
            kernel: Vec::new(),
            orders: Vec::new(),
        };
        let json = serde_json::to_vec(&entry_of(&jk, &j)).unwrap();
        assert!(motion_of(serde_json::from_slice(&json).unwrap()).is_none());
    }

    fn empty_verdict() -> Verdict {
        Verdict {
            kernel: Vec::new(),
            orders: Vec::new(),
        }
    }

    // Value: protects=the proofs and the mounting order of a design hold for every byte the kernel
    // has read: a STEP that names other files, which are not in the key, is never cached, and a
    // file replaced during the run is not stored under its old content; fails_when=only the bytes
    // of the imported file are looked at (the order found for a shorter component is reported for
    // the longer one it collides with, and the viewer shows it as proven); why_new=the verdict
    // cache stood down for such a file and this one did not; seam=none; no_claim=what is read
    // through such a reference (cli_verdict_cache_external_refs.rs).
    #[test]
    fn a_verdict_about_more_than_the_key_holds_is_not_cached() {
        let dir = tempfile::tempdir().unwrap();
        let cache = GateCache {
            dir: dir.path().join("gate"),
            max_bytes: DEFAULT_CACHE_MAX_BYTES,
        };
        let step = dir.path().join("main.step");
        let mut d = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        d.add_imported_asset(datum_core::ir::ImportedAsset {
            path: step.display().to_string(),
            format: datum_core::ir::AssetFormat::Step,
            content_hash: None,
            root: None,
            span: datum_core::Span::new(0, 1),
        });
        std::fs::write(&step, "#1=PRODUCT('a','a','',());").unwrap();
        let alone = cache_key(&d, &[], "7.9.1");
        cache.store(&alone, &empty_verdict()).unwrap();
        assert_eq!(cache.load(&alone), Some(empty_verdict()));

        std::fs::write(&step, "#1=DOCUMENT_FILE('part.stp','',$,#2,'',$);").unwrap();
        let why = cache.store(&alone, &empty_verdict()).unwrap_err();
        assert!(why.contains("changed during the run"), "{why}");
        let names_another = cache_key(&d, &[], "7.9.1");
        let why = cache.store(&names_another, &empty_verdict()).unwrap_err();
        assert!(why.contains("references other files"), "{why}");
        assert!(!cache.path(&names_another).exists());
        // Nor is one reused that somehow got there.
        let entry = serde_json::to_vec(&entry_of(&names_another, &empty_verdict())).unwrap();
        std::fs::write(cache.path(&names_another), entry).unwrap();
        assert!(cache.load(&names_another).is_none());
    }

    // Value: protects=an on-disk entry is a hit only under its own key; a file copied under
    // another key, a corrupt file or a missing one is a miss, never a wrong verdict;
    // fails_when=load_entry stops checking the stored key material or panics on bad JSON;
    // why_new=the tests above round-trip in memory only, never through GateCache's files;
    // seam=none; no_claim=the CLI's cache-hit path and concurrent writers
    #[test]
    fn a_stored_verdict_hits_only_under_its_own_key_and_corruption_misses() {
        let dir = tempfile::tempdir().unwrap();
        let cache = GateCache {
            dir: dir.path().join("gate"),
            max_bytes: DEFAULT_CACHE_MAX_BYTES,
        };
        let a = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let b = design("fn main() { process fdm; emit box(1mm, 1mm, 2mm); }");
        let (ka, kb) = (cache_key(&a, &[], "7.9.1"), cache_key(&b, &[], "7.9.1"));
        assert!(cache.load(&ka).is_none(), "an empty cache misses");
        cache.store(&ka, &empty_verdict()).unwrap();
        assert_eq!(cache.load(&ka), Some(empty_verdict()));
        // The stored file is the cache's own: eviction may delete it.
        assert!(holds_entry(&cache.path(&ka), &format!("{}.json", ka.hex)));
        // A joint entry is no motion verdict.
        assert!(cache.load_motion(&ka).is_none());
        // A's entry placed under B's name is foreign: a miss.
        std::fs::copy(cache.path(&ka), cache.path(&kb)).unwrap();
        assert!(cache.load(&kb).is_none());
        // A truncated entry is a miss, not a panic.
        let bytes = std::fs::read(cache.path(&ka)).unwrap();
        std::fs::write(cache.path(&ka), &bytes[..bytes.len() / 2]).unwrap();
        assert!(cache.load(&ka).is_none());
    }

    // Value: protects=an entry larger than the cap is refused with a reason and leaves no file;
    // fails_when=the size guard is dropped (the store writes then evicts everything else);
    // why_new=no test stores through GateCache; seam=none; no_claim=disk-full or permission errors
    #[test]
    fn an_entry_over_the_cap_is_refused_and_writes_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let cache = GateCache {
            dir: dir.path().join("gate"),
            max_bytes: 4,
        };
        let err = cache
            .store_blob(&"a".repeat(64), b"twelve bytes")
            .unwrap_err();
        assert!(err.contains("larger than the cache cap"), "{err}");
        assert!(!cache.dir.exists() || cache.entries().is_empty());
    }

    // Value: protects=after a store the least recently used entries go first until the total
    // fits the cap, the entry just stored is never evicted, and files the cache does not own
    // (a configured directory's other `.verdict` / `.json` files, even named like an entry)
    // are never deleted; fails_when=the eviction order flips, it skips the cap check, it
    // deletes the new entry or an older foreign file; why_new=evict() had no test, and reviews
    // found it deleting any `*.verdict` file, then any file named like an entry; seam=none;
    // no_claim=filesystems whose modification times cannot be set
    #[test]
    fn a_store_evicts_the_least_recently_used_entries_down_to_the_cap() {
        let dir = tempfile::tempdir().unwrap();
        let cache = GateCache {
            dir: dir.path().to_path_buf(),
            max_bytes: 50,
        };
        // A verdict-cache entry: its magic, then (here) padding — 20 bytes.
        let entry = |fill: u8| {
            let mut b = crate::verdict_cache::MAGIC.to_vec();
            b.resize(20, fill);
            b
        };
        let names = ["1".repeat(64), "2".repeat(64), "3".repeat(64)];
        for (i, n) in names.iter().enumerate() {
            std::fs::write(cache.blob_path(n), entry(b'x')).unwrap();
            let age = std::time::Duration::from_secs(1_000 * (3 - i as u64));
            let t = SystemTime::UNIX_EPOCH + age;
            std::fs::File::options()
                .write(true)
                .open(cache.blob_path(n))
                .unwrap()
                .set_modified(t)
                .unwrap();
        }
        // Older than every entry, but not the cache's: never counted, never deleted.
        let foreign = [
            "notes.verdict",
            "settings.json",
            &format!("{}.json", "A".repeat(64)),
            &format!("{}.json", "5".repeat(64)),
            &format!("{}.{BLOB_EXTENSION}", "6".repeat(64)),
        ];
        for name in foreign {
            let path = cache.dir.join(name);
            std::fs::write(&path, br#"{"tool":"other"}"#).unwrap();
            std::fs::File::options()
                .write(true)
                .open(&path)
                .unwrap()
                .set_modified(SystemTime::UNIX_EPOCH)
                .unwrap();
        }
        // 60 bytes stored, 20 new: the two oldest (names[2], then names[1]) go.
        let new = "4".repeat(64);
        cache.store_blob(&new, &entry(b'y')).unwrap();
        for name in foreign {
            assert!(cache.dir.join(name).exists(), "{name} was deleted");
        }
        let mut kept: Vec<String> = cache
            .entries()
            .into_iter()
            .filter(|e| holds_entry(&e.3, &e.1))
            .map(|e| e.1)
            .collect();
        kept.sort();
        let mut want = vec![
            format!("{}.{BLOB_EXTENSION}", names[0]),
            format!("{new}.{BLOB_EXTENSION}"),
        ];
        want.sort();
        assert_eq!(kept, want);
        assert_eq!(cache.load_blob(&new), Some(entry(b'y')));
    }
}
