//! Milestone 4 — COLLISION-FREE INSERTION ORDER against the solved positions.
//!
//! An assembly you cannot put together IN SOME ORDER is an assembly you cannot
//! build. After the connector-derived [`crate::assembly::solve`] has placed every
//! sub-part, this module asks: does an ORDER exist in which the parts can be added
//! ONE BY ONE, each MOVED into its seated position along its INSERTION AXIS without
//! colliding with the parts already placed?
//!
//! ## The model is a deliberate engineering APPROXIMATION
//!
//! Full assembly-sequence motion planning (an arbitrary curved approach, parts that
//! flex, sub-assemblies built off-line) is out of scope. We approximate it with a
//! GREEDY, straight-line insertion check:
//!
//!  - the GROUND (member `0`) is placed first (it defines the frame);
//!  - each remaining part inserts along a single straight INSERTION AXIS — the
//!    shared assembly axis `+Z`, the axis the bolted/face-mate stack and the coaxial
//!    seats are all built on (the current surface produces only `+Z`-stacked,
//!    pure-translation placements, so `+Z` is the natural insertion direction);
//!  - a part's insertion is sampled at a set of positions from a RETRACTED start
//!    (well OUTSIDE the assembly, high up `+Z`) DOWN to its SEATED position. At
//!    EVERY sample we measure the part's
//!    [`crate::geom::GeometryBackend::common_volume`] against EVERY already-placed
//!    part in its seated position. If every sample is clear, the part can be
//!    inserted given that placed set. The sample COUNT is at least
//!    [`INSERTION_SAMPLES`], but is increased so the inter-sample STEP never exceeds
//!    [`MAX_SAMPLE_STEP_MM`] — point-sampling a straight axis is only sound for a
//!    PRISMATIC part (constant XY cross-section over its height, where a footprint
//!    overlap implies an overlap over the whole Z range and some sample must land in
//!    it); for a NON-PRISMATIC approach (a stepped/ribbed envelope whose cross-section
//!    varies with Z) a collision can hide strictly BETWEEN two coarse samples, so we
//!    bound the step to shrink that blind spot. A finer sweep only ever catches MORE
//!    interference (the safe direction); it never invents one;
//!  - GREEDILY: repeatedly scan the not-yet-placed parts IN MEMBER ORDER, place the
//!    first whose insertion is clear, and repeat. If at some step NO remaining part
//!    has a clear insertion path, the assembly has NO insertion order found and we
//!    name the BLOCKED parts.
//!
//! The retracted part is just its SEATED geometry translated `+Z` by the sample
//! offset, so we reuse the SAME placed handles [`crate::assembly_collision`] and
//! [`crate::accessibility`] measure — no new lowering, no new FFI. A part directly
//! mated to an already-placed part by a COAXIAL connector (a shaft seating INTO a
//! bore) legitimately overlaps it AT THE SEAT (the seated sample, `offset == 0`) —
//! that is the intended shaft-in-bore overlap, not a collision — so a coaxial seat is
//! excused ONLY at the seated sample. At every RETRACTED sample (`offset > 0`) even a
//! coaxial mate must be CLEAR: a part too WIDE to pass the bore mouth fouls its mate
//! on the way in and is correctly BLOCKED. (The collision check, which only looks at
//! the seated positions, excuses the whole pair; here we must still sweep the
//! approach, so the exclusion is narrowed to the seat sample alone.)
//!
//! ## The Pass / Fail / Indeterminate discipline (no false "assemblable")
//!
//! Like the M2 discharge engine, the assembly-collision check, and the
//! accessibility check, the overlap at each sample is decided on the [`Status`]
//! lattice against the [`crate::assembly_collision::PRESS_FIT_ALLOWANCE`] (with the
//! [`crate::discharge::NEAR_BOUNDARY_EPSILON`] band). A part's insertion is:
//!
//!  - CLEAR — every sample against every placed part is a confident `Pass` (no
//!    meaningful overlap), so the part can be inserted;
//!  - BLOCKED — some sample confidently `Fail`s (a real collision with a placed
//!    part), so the part cannot be inserted now;
//!  - INDETERMINATE — no confident block, but some sample could not be confidently
//!    measured (a near-boundary value, or a BACKEND ERROR — the dependency-free
//!    [`crate::geom::StubBackend`] has no kernel). We do NOT treat an unmeasured
//!    sample as clear: an insertion is only CLEAR when every sample is a confident
//!    Pass. So with no OCCT the whole result is `Indeterminate`, NEVER a silent
//!    "assemblable" — `datum-core` proves the logic with no kernel, and the
//!    real-kernel order tests live in `datum-occt`.
//!
//! The conservative direction is the SAFE one: we never claim an order exists
//! without confidently clearing every step.
//!
//! ## Located connectors: every mate axis, both ways
//!
//! With LOCATED connectors (mate frames, `glue` / `nest` / `bolt` / `panel_mount` …) the
//! search is a DISASSEMBLY greedy (`solve_order_located`) and each part leaves along a
//! mate axis instead of `+Z`. The two frames of such a connector COINCIDE, so the operand
//! order of `glue(a, b)` places nothing differently — and must not decide the verdict
//! either. A part held only by such straight mates therefore gets a SET of candidate
//! withdrawals: both directions of every one of its connectors' world mate axes
//! (deduplicated; `both_ways_axes`). It is removable when ONE of them is certified clear
//! (`better` of the candidates' verdicts); the sweep against every present part is what
//! certifies it, so a direction pointing into a partner simply collides. The verdict does
//! not depend on the operand order nor on which connector reached the part first: the set
//! is the same, and since removal only frees space, the greedy's verdict is unique. The
//! candidates are tried in a canonical order (away from the partners first, a heuristic
//! that only orders the work).
//!
//! A direction INTO a body the part touches at its seat (the reverse of a glue line)
//! collides from the first instant, but the next sample may be up to
//! [`MAX_SAMPLE_STEP_MM`] away — a thin pair would tunnel through between them. So each
//! candidate of such a part also sweeps its FIRST step eight times finer (`near_seat`).
//! A retained joint's partner (its snap carve / keyed turn has one sense), a lock collar,
//! a ride link and a bayonet keep their parent connector's single motion, unchanged.
//!
//! ## Along a path: a `rail_along` carriage threaded out
//!
//! When no part leaves along a mate axis, a carriage captured in its guide is run out along its
//! path ([`threading`]), alone or, where what it carries cannot come off it first, together with
//! that: a group put together on the bench ([`InsertionOrder::subassemblies`]) and threaded in as
//! one unit, its [`InsertionOrder::threadings`] entry kept under its base.
//!
//! ## A path with turns, when every straight way is blocked
//!
//! Only when no part leaves along a mate axis (and no maneuver frees one) does the search
//! look for a path with turns ([`rigid_path`]): a single part or a group fastened together,
//! in all six degrees of freedom, with up to two ranged pivots, slides or rails opened
//! meanwhile and closed again. Each leg is certified over its whole interval, the work is
//! counted and bounded, and the poses go into the mounting instructions
//! ([`InsertionOrder::rigid_paths`]). It can only turn a trapped part into an ordered one.
//! Finding no path proves nothing new, so the verdict stays what the straight search said.
//!
//! ## Bolts, washers and panel nuts
//!
//! Hardware goes in like a part ([`hardware`]): somewhere in the order, along a way of its own
//! past what is in by then, reached by its tool there and then, and from then on it is in the
//! way of what comes later. Taking the assembly apart, a part waits for the hardware that holds
//! it, and hardware that is all that keeps a part in comes out before it. In the mounting order
//! each piece goes in as soon as the parts it holds together are in, and later only where it
//! would be in the way ([`InsertionOrder::hardware`]). Hardware that can never go in is why
//! there is no order ([`InsertionOrder::stuck_hardware`]); hardware that could not be placed or
//! measured leaves the order INDETERMINATE.
//!
//! ## Bought parts
//!
//! Environment geometry (`reference(…)`, an import in a mechanism design) is never mounted. What is
//! rigidly fixed to a part is on it from the start: it goes along on every way of that part and is in
//! the way of whatever comes later ([`aboard`]). What stands without being fixed to a part is left
//! out.
//!
//! ## Determinism
//!
//! The ground is placed first; at each step the not-yet-placed parts are scanned in
//! ascending member order and the FIRST clear one is placed; samples run from the
//! retracted start to the seat in a fixed count. Everything is a `Vec`, never a
//! `HashMap`. Finiteness is validated before any coordinate reaches the kernel (a
//! NaN/Inf can FAULT OCCT).
//!
//! ## The pruned search (perf) and its one documented difference
//!
//! The greedy above, run literally, is `O(N³·S)` kernel booleans: every pass re-sweeps
//! every remaining part against every present part at every sample, and throws the
//! results away (a 32-link glued chain took ~7 minutes). [`solve_order`] runs the
//! [`OrderSearch::Pruned`] search, which reaches the SAME choices by four
//! verdict-preserving rules:
//!
//!  1. PER-PAIR MEMO. A part's sweep verdict along one candidate withdrawal is the WORST
//!     of its per-pair verdicts (`Fail` > `Indeterminate` > `Pass`), and a pair's verdict
//!     depends only on the two members and the candidate — their geometry, the moving
//!     part's axis, retraction, sample grid and joint motion, and whether they are a
//!     coaxial seat — never on which OTHER members are present. So each `(moving,
//!     candidate, other)` triple is swept once and reused by every later pass; the
//!     candidates are tried in order and the first certified clear one decides.
//!  2. BOUNDING-BOX GATING. A sample is skipped without a boolean when the moving part's
//!     conservative box, shifted to that sample, is PROVABLY apart from the other part's
//!     box (separated by more than
//!     [`crate::assembly_collision::PREFILTER_MARGIN_MM`] along some axis — the same
//!     test and margin as the collision prefilter). The candidate samples are found
//!     analytically (the box slides linearly along the axis), so the work per pair is
//!     proportional to the samples where the two boxes come close — independent of how
//!     far the retraction reaches, i.e. of the whole assembly's extent. The sample GRID
//!     itself is unchanged (moving it would change which samples a non-prismatic
//!     collision can hide between), so every sample that is still measured is measured
//!     at the same offset as before. A keyed joint's assembly turn is gated the same way:
//!     the turning body stays inside the sphere of radius
//!     [`crate::joint::reach_from`] around the joint, and inside the box of its rotated
//!     box corners at each sampled angle.
//!  3. EARLY TERMINATION. The pick is "the first clear PREFERRED part (no dependents /
//!     on the frontier) in member order, else the first clear part"; the pruned scan
//!     tries the preferred parts first and stops at the first clear one, so a pass costs
//!     `O(candidates tried)`, not `O(remaining)`. Only a stalled pass (nothing clear)
//!     scans everything — which it must, to tell `Blocked` from `Indeterminate`.
//!  4. Per-member tables (handles, boxes, candidate axes + retractions, the coaxial-seat
//!     pairs, the dependency counts) are built once instead of once per pass; a maneuver
//!     moves its cluster's handles and boxes and refreshes the retractions.
//!
//! THE ONE DIFFERENCE from the exhaustive reference ([`OrderSearch::Exhaustive`], kept
//! behind [`INSERTION_EXHAUSTIVE_ENV`]): a sample whose boolean would FAIL TO MEASURE (a
//! kernel error, or a non-confident value) on PROVABLY SEPARATED geometry is a proven
//! clear sample instead of an `Indeterminate` one — exactly the collision prefilter's
//! rule. Disjoint conservative boxes prove the zero overlap the kernel could not report,
//! so this is never less safe; but it can turn an `Indeterminate` order into a decided
//! one, so the docs and tests do not claim the two searches are identical there. (And the
//! reference takes a part out along straight ways only: where one comes in round a corner it
//! finds another order, or none.) Everywhere else the orders, verdicts and detail lines are
//! identical.
//!
//! ## Samples judged on meshes, pairs in parallel
//!
//! With collision meshes ([`crate::collide`], unless [`crate::collide::MESH_ENV`] is off) a
//! sweep's samples are judged on the two parts' meshes — the same grid, window and box gate
//! ([`mesh_sweep_plan`]): apart by `d` proves the offsets within `d` clear, a contact within
//! the band passes, a proven overlap fails the sweep. A sample deeper than the band is proven
//! deepest first (a few proofs per sweep); what stays undecided is measured by the kernel
//! boolean exactly as the reference measures a sample — but only when no proven collision
//! already fails the sweep (any failing sample fails it, so the verdict is the same), the
//! deepest first, on bodies clipped to where they can meet ([`resolve_offsets`]).
//!
//! The mesh half of a pair is pure, so [`LocatedGeom::status_pruned`] judges a member's
//! pairs IN PARALLEL ([`LocatedGeom::prefill`]: growing batches of candidate slots, each
//! slot's likeliest blockers first) into the per-pair memo, and then replays the reference
//! decisions — candidates in order, the first certified clear one deciding — over those
//! verdicts. A pair's verdict never depends on the order it was computed in, so the order,
//! the withdrawals and every verdict are those of the sequential search.

use std::collections::{BTreeMap, BTreeSet};

mod aboard;
mod advanced;
mod bench;
mod dismantle;
mod fastener_path;
pub(crate) mod hardware;
mod links;
mod pieces;
mod reach;
mod rigid_path;
mod stack;
pub mod threading;
use aboard::Aboard;
use bench::Piece;
use dismantle::{
    cannot_leave, hardware_status, hits_the_chain, hopeless_bolts, stuck_hardware, Dismantling,
    Judge, Pruned,
};
pub use fastener_path::{FastenerPath, FastenerPose};
pub use hardware::{HardwareKind, HardwareStep, StuckHardware};
pub use rigid_path::{PathJoint, RigidPath, RigidWaypoint, MAX_PATH_JOINTS};

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::{
    box_separation, member_box, trusted_box, CoaxialPairs, PREFILTER_MARGIN_MM, PRESS_FIT_ALLOWANCE,
};
use crate::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use crate::geom::{
    lower_with_placements_with_warnings, placement_of, BBox, GeometryBackend, GeometryError,
    GeometryResult, Handle, Placements,
};
use crate::ir::{ConnectorKind, Design};

/// The world axes, in the order a way along them is tried.
const WORLD: [[f64; 3]; 6] = [
    [0.0, 0.0, 1.0],
    [0.0, 0.0, -1.0],
    [1.0, 0.0, 0.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, -1.0, 0.0],
];

/// The horizontal diagonals (+Z is up: straight ±Z legs already lift and lower).
const DIAGONALS: [[f64; 3]; 4] = {
    const H: f64 = std::f64::consts::FRAC_1_SQRT_2;
    [[H, H, 0.0], [H, -H, 0.0], [-H, H, 0.0], [-H, -H, 0.0]]
};

/// The environment variable that switches [`solve_order`] back to the EXHAUSTIVE
/// reference search ([`OrderSearch::Exhaustive`]) — `1`, `true`, `on` or `yes`
/// (case-insensitive); anything else (or unset) runs the pruned search. Read once per
/// [`solve_order`] call, never by the evaluator.
pub const INSERTION_EXHAUSTIVE_ENV: &str = "DATUM_INSERTION_EXHAUSTIVE";

/// Which insertion-order SEARCH [`solve_order_with_search`] runs (see the module docs,
/// "The pruned search").
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum OrderSearch {
    /// Per-pair memo + bounding-box gating + early termination: the same order and
    /// verdicts as [`OrderSearch::Exhaustive`], except that an unmeasurable sample on
    /// provably separated geometry is a proven clear sample. The default.
    #[default]
    Pruned,
    /// The reference: every pass sweeps every remaining part against every present part
    /// at every sample (the pre-pruning behaviour, kept for equivalence tests and A/B
    /// runs via [`INSERTION_EXHAUSTIVE_ENV`]).
    Exhaustive,
}

impl OrderSearch {
    /// The search [`INSERTION_EXHAUSTIVE_ENV`] selects.
    pub fn from_env() -> Self {
        Self::from_env_value(std::env::var(INSERTION_EXHAUSTIVE_ENV).ok().as_deref())
    }

    /// The search an [`INSERTION_EXHAUSTIVE_ENV`] value selects (`None` = unset).
    pub fn from_env_value(value: Option<&str>) -> Self {
        let on = value.is_some_and(|v| {
            matches!(
                v.trim().to_ascii_lowercase().as_str(),
                "1" | "true" | "on" | "yes"
            )
        });
        if on {
            OrderSearch::Exhaustive
        } else {
            OrderSearch::Pruned
        }
    }
}

/// The MINIMUM number of positions along the insertion axis each part's envelope is
/// sampled at, from the RETRACTED start (sample `0`) down to the SEATED position (the
/// last sample). Eight samples (the spec's suggested `N`) balance catching an
/// interference along the approach against the cost of a kernel boolean per sample
/// per already-placed part. The ACTUAL count ([`sample_count`]) is at least this, and
/// is raised when the travel is long enough that the inter-sample step would exceed
/// [`MAX_SAMPLE_STEP_MM`]. A larger count only ever catches MORE interference (the
/// safe direction); it never invents one.
pub const INSERTION_SAMPLES: usize = 8;

/// The maximum inter-sample STEP (mm) along the insertion axis: [`sample_count`]
/// raises the sample count until the spacing between consecutive samples is at most
/// this, bounding the blind spot in which a NON-PRISMATIC part's collision could hide
/// between two samples. Conservative — a smaller step only catches more interference.
pub const MAX_SAMPLE_STEP_MM: f64 = 2.0;

/// The overlap allowance (mm³) for a SWEPT-MOTION clearance sample — the assembly-motion
/// inference straight-pull ([`conservative_separation_status`]) and intermediate-twist
/// ([`conservative_twist_clearance`]) sweeps. It is MUCH stricter than the seated
/// [`PRESS_FIT_ALLOWANCE`] (1.0 mm³): a press fit is an INTENDED static interference held at
/// the seat, but a body moving THROUGH another is driving through material — a lug that
/// intersects even ~0.5 mm³ mid-insert/twist is a real foul, not a fit. So the motion path
/// must not inherit the 1.0 mm³ tolerance (it would wave a 0.5 mm³ gouge through as "clear").
///
/// The value is NOT zero: a boolean `common_volume` between two tessellation-free B-reps in
/// tangent sliding contact still returns a thin non-zero sliver from kernel round-off /
/// tangent-face fuzz. `1e-2` mm³ (0.01 mm³) sits just above that numeric noise floor
/// (100× below the press-fit allowance, and well below the [`NEAR_BOUNDARY_EPSILON`]-wide
/// determinism band's reach into a real overlap) yet far below any physical lug section — so
/// a ~0.5 mm³ intersection is a confident `Fail`, while sub-0.01 mm³ contact fuzz stays clear.
pub const MOTION_CLEARANCE_ALLOWANCE: f64 = 1.0e-2;

/// A hard CEILING on the number of insertion samples, so a pathological assembly
/// extent (a part placed millions of mm out) cannot blow up the kernel-boolean count.
/// Far above any realistic mechanical assembly's needed resolution.
const MAX_SAMPLES: usize = 4096;

/// The number of insertion samples for a sweep of `travel` mm: at least
/// [`INSERTION_SAMPLES`], raised so the inter-sample step is `<= `[`MAX_SAMPLE_STEP_MM`],
/// and capped at [`MAX_SAMPLES`]. Deterministic in `travel`.
pub(crate) fn sample_count(travel: f64) -> usize {
    if !(travel.is_finite() && travel > 0.0) {
        return INSERTION_SAMPLES;
    }
    // Samples needed to bound the step: `travel / (count - 1) <= step` => at least
    // `travel / step + 1` points. `ceil` so the step never exceeds the bound.
    //
    // Clamp the FLOAT before the `as usize` cast: a finite-but-huge travel would
    // saturate the cast to `usize::MAX`, and the `+ 1` then OVERFLOWS — a debug-build
    // panic, or a release wrap to 0 that clamps DOWN to the minimum (a too-coarse sweep
    // that could miss a collision). `MAX_SAMPLES` is the ceiling regardless, so saturate
    // there.
    let needed_f = (travel / MAX_SAMPLE_STEP_MM).ceil();
    let needed = if needed_f >= MAX_SAMPLES as f64 {
        MAX_SAMPLES
    } else {
        needed_f as usize + 1
    };
    needed.clamp(INSERTION_SAMPLES, MAX_SAMPLES)
}

/// The extra RETRACTION margin (mm) added beyond the assembly's own axial extent
/// when choosing the retracted start, so a part begins its insertion FULLY CLEAR of
/// every already-placed part before sliding down to its seat. Conservative: a larger
/// retraction only lengthens the swept approach, never shortens it.
pub const RETRACTION_MARGIN_MM: f64 = 25.0;

/// The fixed parameters of the straight-line insertion SWEEP, shared by every
/// candidate in one search: the retracted-start `+Z` offset (mm) and the bounded
/// sample COUNT. Computed once in [`solve_order`] so the sweep — and thus the found
/// order — stays deterministic.
#[derive(Clone, Copy, Debug)]
struct Sweep {
    /// The retracted-start offset (mm): the part begins its insertion this far up
    /// `+Z`, fully clear of every placed part, and descends to the seat (offset `0`).
    retraction: f64,
    /// The number of samples along the sweep (at least [`INSERTION_SAMPLES`], raised
    /// so the inter-sample step is bounded by [`MAX_SAMPLE_STEP_MM`]).
    samples: usize,
}

/// The outcome of the greedy insertion-order search.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum OrderOutcome {
    /// A full collision-free insertion order was found (every part placed).
    #[default]
    Ordered,
    /// No insertion order was found: at some step every remaining part was
    /// confidently BLOCKED by an already-placed part. The [`InsertionOrder::blocked`]
    /// list names them.
    Blocked,
    /// The order could not be confidently decided: at some step no remaining part
    /// was confidently clear, and at least one could not be confidently measured (a
    /// near-boundary value, or no kernel — the stub). A SOFT fail, NEVER a silent
    /// "assemblable". The [`InsertionOrder::blocked`] list names the parts that
    /// remained un-placed.
    Indeterminate,
}

impl OrderOutcome {
    /// A short, stable label for reports.
    pub fn label(self) -> &'static str {
        match self {
            OrderOutcome::Ordered => "ORDERED",
            OrderOutcome::Blocked => "NO-ORDER",
            OrderOutcome::Indeterminate => "INDETERMINATE",
        }
    }
}

/// The result of the insertion-order search: the outcome, the order found so far
/// (the parts placed, in placement order), and the parts that could not be placed.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct InsertionOrder {
    /// The greedy outcome.
    pub outcome: OrderOutcome,
    /// The members placed, in the order they were placed (member indices). For an
    /// [`OrderOutcome::Ordered`] result this is EVERY member; otherwise it is the
    /// prefix that could be placed before the search stalled.
    pub order: Vec<usize>,
    /// The members that could NOT be placed (empty for [`OrderOutcome::Ordered`]).
    /// For a [`OrderOutcome::Blocked`] result these are confidently blocked; for an
    /// [`OrderOutcome::Indeterminate`] result their insertion could not be measured.
    pub blocked: Vec<usize>,
    /// A human-readable detail line.
    pub detail: String,
    /// When a ride's chain decided the outcome (the rest of the assembly ordered): its
    /// localized diagnostics (`E0763`–`E0767`, `W0750`), to report INSTEAD of a generic
    /// "no order"; when a screwed part the view could not turn left it INDETERMINATE: its
    /// `W0771`. Spring mounting uses the same localized order-diagnostic channel.
    pub chain_diagnostics: Vec<crate::diag::Diagnostic>,
    /// For an ordered result: each member's CERTIFIED withdrawal direction (a unit world
    /// vector — it goes IN along the opposite), by member index (`None` for the ground and
    /// for a member with a way of its own: a path, a threading, a ride's chain).
    pub withdrawals: Vec<Option<[f64; 3]>>,
    /// MANEUVERS of the located search, in DISASSEMBLY order: a free rigid cluster moved
    /// along its free joint direction (a board lifted off its rest, a yoke raised on its
    /// slides) so a part can come out. In the mounting order each is undone (lowered back)
    /// after the parts that went in while it stood displaced. Empty when none was needed.
    pub maneuvers: Vec<Maneuver>,
    /// An L-shaped withdrawal's FIRST leg per member (unit axis, length), or `None` for a
    /// straight one: the member left along it first, then along its `withdrawals` axis
    /// (so it goes in the other way round). Empty when none was recorded.
    pub withdrawal_pre: Vec<Option<([f64; 3], f64)>>,
    /// Certified screw exits that change the screw axis, by member.
    pub fastener_paths: BTreeMap<usize, FastenerPath>,
    /// Certified rigid pose paths, keyed by member or by a group's base.
    pub rigid_paths: BTreeMap<usize, RigidPath>,
    /// Spring seating and preload actions, in mounting order.
    pub spring_steps: Vec<crate::spring_mount::SpringStep>,
    /// SUBASSEMBLIES, in mounting order: parts that are put together on their own first and
    /// then go in as ONE unit — joined by fasteners or dovetails (the spring-mounting search, a
    /// path with turns), or by whatever hangs them on a part threaded in along its path
    /// ([`Self::threadings`]). Their members stand together in [`Self::order`], in their pre-assembly
    /// order (the first is the group's base). Empty when none was needed.
    pub subassemblies: Vec<Subassembly>,
    /// CARRIES of the spring-mounting search, in mounting order: a closing member brought
    /// home through its closing stroke by the guides of its coils. In [`Self::order`] the
    /// closing member stands right before its carriers. Empty when none was needed.
    pub carries: Vec<Carry>,
    /// The pose the parts are put together in when that is not the pose the deliverable is
    /// emitted at, and the motion from there ([`crate::mounting_pose`]): the directions and
    /// paths above are those of that pose. `None`: the emitted pose.
    pub mounting_pose: Option<crate::mounting_pose::MountingPose>,
    /// THREADINGS of the located search, by member: a `rail_along` carriage that leaves
    /// (goes in) only along its path, from an open end, or the track over a carriage that holds
    /// without it ([`threading::Threading`]). The base of a pre-assembled group
    /// ([`Self::subassemblies`]) goes in with the whole group. Empty when none was needed.
    pub threadings: BTreeMap<usize, threading::Threading>,
    /// Every bolt (with its washer) and panel nut going in, in mounting order ([`hardware`]):
    /// as soon as the parts it holds together are in, and later only where it would be in the
    /// way of something. Empty when there is no order.
    pub hardware: Vec<HardwareStep>,
    /// The hardware that cannot go in, when that is why there is no order.
    pub stuck_hardware: Vec<StuckHardware>,
    /// How each ride's chain goes into its track ([`crate::ride_assembly`]), when the chains
    /// were proven to.
    pub chain_ways: Vec<crate::ride_assembly::ChainWay>,
    /// What its retained joint adds to a member's way out ([`Self::withdrawals`]), by member.
    pub joint_ways: BTreeMap<usize, JointWay>,
}

/// See [`InsertionOrder::joint_ways`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointWay {
    /// The partner of a keyed joint first turns by `angle` (radians, right-handed) about the
    /// world `axis` through `origin`, then leaves straight. (Where the assembly was solved: a
    /// maneuver moves the axis along.)
    Turned {
        axis: [f64; 3],
        origin: [f64; 3],
        angle: f64,
    },
    /// A lock collar slides only so far (mm): to where it is parked on its socket.
    Parked { travel: f64 },
}

/// One carry of the mounting order (see [`InsertionOrder::carries`]): `closer` goes in to
/// `stroke` mm short of its seat (its coils relaxed) and is held there, each of `carriers`
/// goes in through it and its coil until its stop meets it, and then all of them go home
/// together, compressing the coils, along the opposite of `closer`'s withdrawal.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Carry {
    pub closer: usize,
    /// The guides that carry it, in the order they go in.
    pub carriers: Vec<usize>,
    /// The closing stroke (mm).
    pub stroke: f64,
    /// `(carrier, spring site)`: the coils each carrier goes in through, by carrier.
    pub threads: Vec<(usize, usize)>,
    /// The CARRIER GROUPS, in the order they go in: each guide with the parts fastened to it
    /// that come in with it, in their pre-assembly order (the group's base first). A guide
    /// fastened to nothing else is a group of one; a group of more than one member is put
    /// together on its own ([`InsertionOrder::subassemblies`] holds it too) and threaded in as
    /// one unit. Empty for a carry recorded before carrier groups existed: then every guide
    /// goes in on its own.
    pub carrier_groups: Vec<Vec<usize>>,
    /// Whether the carry requires the coils to be kept centered on the guide axes.
    pub center_coils: bool,
}

/// One pre-assembled group of the mounting order (see [`InsertionOrder::subassemblies`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Subassembly {
    /// The members in their pre-assembly order: the base first, then each one going onto
    /// the ones before it along its own [`InsertionOrder::withdrawals`] direction (reversed).
    pub members: Vec<usize>,
    /// The unit world direction the whole group was withdrawn along: it goes in along the
    /// opposite, every member moving together. Zero where its base has a path of its own
    /// ([`InsertionOrder::rigid_paths`], [`InsertionOrder::threadings`]).
    pub axis: [f64; 3],
}

/// One maneuver of the insertion search (see [`InsertionOrder::maneuvers`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Maneuver {
    /// The rigid cluster moved (member indices, ascending).
    pub members: Vec<usize>,
    /// The unit world direction it was moved along IN DISASSEMBLY (it goes back along the
    /// opposite while mounting).
    pub axis: [f64; 3],
    /// How far (mm).
    pub distance: f64,
    /// How many members had been taken out before it (disassembly order).
    pub after_removed: usize,
    /// The connector whose free motion it uses (a `rest` or a `slide` / `rail`).
    pub connector: usize,
}

impl InsertionOrder {
    /// Whether a full collision-free insertion order was found.
    pub fn is_ordered(&self) -> bool {
        self.outcome == OrderOutcome::Ordered
    }

    /// Whether the search confidently found NO insertion order (some part is
    /// genuinely blocked in every order the greedy search reached). The CLI exits
    /// nonzero iff this holds (an indeterminate result is a soft fail, like a
    /// collision / an obstruction).
    pub fn has_no_order(&self) -> bool {
        self.outcome == OrderOutcome::Blocked
    }

    /// Whether the order could not be confidently decided (a soft fail).
    pub fn is_indeterminate(&self) -> bool {
        self.outcome == OrderOutcome::Indeterminate
    }

    /// The order of what is mounted ([`Design::is_environment`]). The located searches leave out
    /// what is not, but for a bought part that goes on later than the part it is fixed to; the one
    /// along `+Z` brings it in like a part.
    pub fn without_environment(mut self, design: &Design, graph: &AssemblyGraph) -> Self {
        let mounted = |m: usize| {
            let part = graph.parts.get(m);
            m == 0 || part.is_some_and(|p| !design.is_environment(p.shape))
        };
        self.hardware.retain(|h| h.members.into_iter().any(mounted));
        for h in &mut self.hardware {
            let before = self.order.iter().take(h.after);
            h.after = before.filter(|&&m| mounted(m)).count();
        }
        self.order.retain(|&m| mounted(m));
        self
    }
}

/// SEARCH for a collision-free insertion ORDER over the SOLVED assembly.
///
/// Greedy: the ground (member `0`) is placed first; then, repeatedly, the
/// not-yet-placed members are scanned in ascending member order and the FIRST one
/// whose straight-line `+Z` insertion is CLEAR of every already-placed member (every
/// sample's [`GeometryBackend::common_volume`] confidently below the press-fit
/// allowance) is placed. The search stops when every member is placed (an order is
/// found) or no remaining member can be confidently inserted (no order — naming the
/// blocked parts, or indeterminate if a measurement was missing).
///
/// Lowers the design ONCE with [`crate::geom::lower_with_placements`] (the SOLVED transforms),
/// reusing the same placed handles the assembly-collision / accessibility checks
/// measure. Generic over any [`GeometryBackend`]; with the dependency-free
/// [`crate::geom::StubBackend`] every overlap measurement is a backend error, so no
/// part can be confidently cleared once another is placed => the result is
/// `Indeterminate` (never a silent "assemblable"). Deterministic.
///
/// Runs the search [`OrderSearch::from_env`] selects — the pruned one unless
/// [`INSERTION_EXHAUSTIVE_ENV`] asks for the exhaustive reference.
/// For a threaded ride the order relies on the emitted assembly's separate circulation
/// certificate, including the static clearance required by [`crate::ride_motion::check_threading`].
pub fn solve_order(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
) -> InsertionOrder {
    solve_order_with(design, graph, solved, backend, &[])
}

/// [`solve_order`] with the joint connectors whose snap interference is NOT certified
/// (`uncertified`: their features were altered in their parts — the joint report's
/// `intact` FAIL). Such a joint's partner moves straight, with NO carved interference:
/// its overlap is a collision like any other (review 9). Runs the search
/// [`OrderSearch::from_env`] selects.
pub fn solve_order_with(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
) -> InsertionOrder {
    solve_order_with_search(
        design,
        graph,
        solved,
        backend,
        uncertified,
        OrderSearch::from_env(),
    )
}

/// The pruned search ([`solve_order_with_search`]) with every maneuver trial started
/// UNSEEDED: no pair verdict known at the stall is carried into a trial, each judges every
/// pair again. The reference the trials' seeding is tested against (the two must agree);
/// never used by the checks.
#[doc(hidden)]
pub fn solve_order_with_unseeded_trials(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
) -> InsertionOrder {
    if graph.parts.is_empty()
        || !design.spring_sites.is_empty()
        || !design
            .connectors
            .iter()
            .any(|c| crate::assembly::connector_is_located(design, c))
    {
        // No located connector: no maneuver, nothing seeded.
        return solve_order_with_search(
            design,
            graph,
            solved,
            backend,
            uncertified,
            OrderSearch::Pruned,
        );
    }
    solve_order_located(
        design,
        graph,
        solved,
        backend,
        uncertified,
        OrderSearch::Pruned,
        false,
    )
}

/// [`solve_order_with`] with an explicit [`OrderSearch`] (no environment lookup): the
/// equivalence tests run both searches on the same design.
pub fn solve_order_with_search(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
    search: OrderSearch,
) -> InsertionOrder {
    let mut untraced = Vec::new();
    let order = solve_order_legacy(
        design,
        graph,
        solved,
        backend,
        uncertified,
        search,
        &mut untraced,
    );
    fold_untraced(design, graph.parts.len(), order, &untraced)
}

/// A search outcome on a view with screwed parts it could not turn (`untraced`, `W0771`):
/// they were swept at their modeled angle only — a found order may not exist at another
/// angle, and a trap may be the missing envelope's (no thread-zone exemption) — so the
/// outcome is INDETERMINATE, naming them; their `W0771`s are its localized diagnostics.
fn fold_untraced(
    design: &Design,
    n: usize,
    order: InsertionOrder,
    untraced: &[crate::mechanism::UntracedTurn],
) -> InsertionOrder {
    let Some(first) = untraced.first() else {
        return order;
    };
    let mut chain_diagnostics = order.chain_diagnostics;
    chain_diagnostics.extend(untraced.iter().map(|u| u.warning(design)));
    InsertionOrder {
        outcome: OrderOutcome::Indeterminate,
        blocked: (0..n).collect(),
        detail: format!(
            "insertion order is indeterminate: {}, and a search at that angle alone decides \
             nothing ({}); not reported as decided",
            first.note(),
            order.detail
        ),
        chain_diagnostics,
        ..Default::default()
    }
}

/// [`solve_order_with_search`] before its [`fold_untraced`]: the legacy `+Z` lowering
/// records the screwed parts its view could not turn in `untraced`.
fn solve_order_legacy(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
    search: OrderSearch,
    untraced: &mut Vec<crate::mechanism::UntracedTurn>,
) -> InsertionOrder {
    let n = graph.parts.len();
    if n == 0 {
        return InsertionOrder {
            outcome: OrderOutcome::Ordered,
            detail: "no assembly members to order".to_string(),
            ..Default::default()
        };
    }

    // An assembly with LOCATED (frame-mated) connectors inserts each such part along
    // its own mate axis — a general direction, not `+Z` — via the disassembly search
    // below. A legacy-only assembly takes the exact historical `+Z` path.
    if !design.spring_sites.is_empty()
        || design
            .connectors
            .iter()
            .any(|c| crate::assembly::connector_is_located(design, c))
    {
        return solve_order_located(design, graph, solved, backend, uncertified, search, true);
    }

    // Build the assembly once, capturing each member's placed (SEATED) handle — the
    // same lowering the collision / accessibility checks use, so geometry and
    // positions agree by construction.
    let placements = match lower_with_placements_with_warnings(design, backend) {
        Ok(l) => {
            *untraced = l.untraced;
            l.placements
        }
        Err(diags) => {
            let detail = diags
                .first()
                .map(|d| format!("geometry could not be built: {}", d.message))
                .unwrap_or_else(|| "geometry could not be built".to_string());
            // No geometry => no sample can be measured => cannot confirm an order.
            return InsertionOrder {
                outcome: OrderOutcome::Indeterminate,
                blocked: (0..n).collect(),
                detail,
                ..Default::default()
            };
        }
    };

    // SOUNDNESS GUARD: the single straight `+Z` insertion axis is only valid for
    // PURE-TRANSLATION placements. Most connectors emit those, but a BAYONET joint
    // seats a part with a real Rz(lock_angle) twist (a non-identity solved rotation),
    // so this guard correctly and EXPECTEDLY degrades a bayonet-containing assembly to
    // `Indeterminate`: a single straight `+Z` drop cannot express the insert-then-twist
    // motion (that compound insert+twist path is produced later by the robot_plan
    // module, not by this insertion-order solver). Do NOT weaken this guard to admit a
    // rotated placement — if a member is placed with a rotation (or any non-finite
    // transform), a part needing a rotated/lateral approach could not be cleared by a
    // `+Z` drop and we must NOT silently report it `Ordered`. Degrade the whole search
    // to `Indeterminate` (a soft fail) rather than trust the `+Z`-only model.
    for m in 0..n {
        if let Some(tf) = solved.placement(m) {
            if !(tf.is_finite() && tf.rotation_is_identity()) {
                return InsertionOrder {
                    outcome: OrderOutcome::Indeterminate,
                    blocked: (0..n).collect(),
                    detail: format!(
                        "insertion order is indeterminate: part #{m} has a non-pure-translation \
                         solved placement (a rotation or a non-finite transform), so a single \
                         straight +Z insertion axis is not sound; not silently reported as \
                         assemblable"
                    ),
                    ..Default::default()
                };
            }
        }
    }

    // The retracted start offset (mm) along +Z: the whole assembly's axial extent
    // plus a margin, so a part begins fully clear of every placed part. Each member's
    // height is the exact IR height (on-axis primitive) or a MEASURED bounding-box span
    // (imported B-rep). If a member's height is genuinely unknowable (no IR height AND
    // unmeasurable — e.g. no kernel), the standoff cannot be established safely, so the
    // order is `Indeterminate` — NEVER a silent 0.0 under-count (the UNSAFE direction: a
    // too-low retracted start can report a colliding pull as clear).
    let retraction = match retraction_offset(design, graph, solved, &placements, backend) {
        Some(r) => r,
        None => {
            return InsertionOrder {
                outcome: OrderOutcome::Indeterminate,
                blocked: (0..n).collect(),
                detail: "insertion order is indeterminate: an imported member's axial height \
                         could not be measured (no kernel, no placed handle, or a non-finite \
                         bounding box), so the retracted start cannot be established safely; \
                         not silently reported as assemblable"
                    .to_string(),
                ..Default::default()
            };
        }
    };

    // The sample count for this sweep: at least INSERTION_SAMPLES, raised so the
    // inter-sample step is bounded (closing the non-prismatic between-samples blind
    // spot). Fixed for the whole search, so the order stays deterministic.
    let sweep = Sweep {
        retraction,
        samples: sample_count(retraction),
    };

    let mut placed = vec![false; n];
    let mut order: Vec<usize> = Vec::with_capacity(n);

    // The ground is placed first; it defines the frame and needs no insertion.
    placed[0] = true;
    order.push(0);

    // The pruned search's constant tables (built once, not once per pass): each
    // member's seated handle and conservative box, the coaxial seats, and the per-pair
    // memo. The exhaustive reference keeps the original per-candidate sweep.
    let neighbors = neighbor_lists(graph);
    let mut pruned = match search {
        OrderSearch::Exhaustive => None,
        OrderSearch::Pruned => {
            let handles: Vec<Option<Handle>> = graph
                .parts
                .iter()
                .map(|p| placement_of(&placements, p.shape))
                .collect();
            let boxes: Vec<Option<BBox>> = handles
                .iter()
                .map(|h| h.and_then(|h| member_box(backend, h)))
                .collect();
            Some(PlusZTables {
                handles,
                boxes,
                coax: CoaxialPairs::new(design, graph),
                memo: PairMemo::new(n),
            })
        }
    };

    // Greedy: each pass places at most one part (the first member-order part with a
    // clear insertion). At most `n` passes (one part per pass), so the loop always
    // terminates — no motion search, no backtracking.
    loop {
        let remaining: Vec<usize> = (0..n).filter(|&m| !placed[m]).collect();
        if remaining.is_empty() {
            // Every part placed: a full collision-free order exists, if the bolts fit in.
            let stack = stack::Stack {
                design,
                graph,
                solved,
                handles: graph
                    .parts
                    .iter()
                    .map(|p| placement_of(&placements, p.shape))
                    .collect(),
                gated: search == OrderSearch::Pruned,
                sweep,
            };
            let fitted = stack.fit(backend, order, |backend, c, placed| match pruned.as_mut() {
                None => insertion_status(design, graph, &placements, backend, c, placed, sweep),
                Some(t) => t.status(backend, c, placed, sweep),
            });
            return match fitted {
                stack::Fitted::Order(order, hardware) => InsertionOrder {
                    outcome: OrderOutcome::Ordered,
                    detail: order_detail(&order_excluding_ground(&order)),
                    order,
                    withdrawals: (0..n).map(|m| (m > 0).then_some(WORLD[0])).collect(),
                    hardware,
                    ..Default::default()
                },
                stack::Fitted::Short(order) => *order,
                stack::Fitted::Stuck(status, blocked, stuck_hardware) => {
                    let (outcome, lead) = if status == Status::Fail {
                        (OrderOutcome::Blocked, "no insertion order")
                    } else {
                        (
                            OrderOutcome::Indeterminate,
                            "insertion order is indeterminate, not silently reported as assemblable",
                        )
                    };
                    let why: Vec<&str> = stuck_hardware.iter().map(|s| s.why.as_str()).collect();
                    InsertionOrder {
                        outcome,
                        order: vec![0],
                        detail: format!(
                            "{lead}: parts {} and their bolts keep each other out: {}",
                            member_list(&blocked),
                            why.join("; ")
                        ),
                        blocked,
                        stuck_hardware,
                        ..Default::default()
                    }
                }
            };
        }

        // Evaluate every remaining part's insertion against the placed set, tracking:
        //  - the first CLEAR candidate WITH a placed graph neighbour (the
        //    connector-consistent choice), and the first CLEAR candidate overall (a
        //    fallback so an isolated/disconnected part is never stranded);
        //  - whether any remaining part was merely INDETERMINATE (so a stall is
        //    reported as indeterminate, never a false "no order").
        //
        // CONNECTOR-CONSISTENT ORDER: when several parts are insertable we place one
        // that already mates onto a placed part, so the found order never lists a part
        // ahead of the part it mates onto (matching the BFS-from-ground discipline the
        // solver and `instructions()` use, making the order buildable as instructions).
        // The BLOCKED / INDETERMINATE classification is still made over the WHOLE
        // remaining set, so restricting the *order* never turns a genuine block into a
        // false pass or a false no-order.
        //
        // Prefer a connector-consistent placement; fall back to any clear part so a
        // disconnected member is never stranded by the ordering preference.
        let (pick, any_indeterminate) = pick_candidate(
            &remaining,
            |c| match search {
                OrderSearch::Exhaustive => has_placed_neighbor_or_isolated(graph, c, &placed),
                OrderSearch::Pruned => placed_neighbor_or_isolated(&neighbors, c, &placed),
            },
            search,
            |c| match pruned.as_mut() {
                None => insertion_status(design, graph, &placements, backend, c, &placed, sweep),
                Some(t) => t.status(backend, c, &placed, sweep),
            },
        );
        if let Some(candidate) = pick {
            placed[candidate] = true;
            order.push(candidate);
            continue;
        }

        // No remaining part could be confidently inserted. If any was merely
        // indeterminate, the result is INDETERMINATE (a soft fail, never a silent
        // "assemblable"); otherwise every remaining part is confidently BLOCKED.
        let outcome = if any_indeterminate {
            OrderOutcome::Indeterminate
        } else {
            OrderOutcome::Blocked
        };
        let detail = match outcome {
            OrderOutcome::Blocked => format!(
                "no insertion order: parts {} are blocked in every order found \
                 (each collides with an already-placed part along its insertion axis)",
                member_list(&remaining)
            ),
            OrderOutcome::Indeterminate => format!(
                "insertion order is indeterminate: parts {} could not be confidently inserted \
                 (some sample overlap could not be measured — e.g. no kernel); \
                 not silently reported as assemblable",
                member_list(&remaining)
            ),
            OrderOutcome::Ordered => String::new(),
        };
        return InsertionOrder {
            outcome,
            order,
            blocked: remaining,
            detail,
            ..Default::default()
        };
    }
}

/// The insertion-order search for an assembly with LOCATED connectors: a member held only
/// by straight located mates (`glue`, `nest`, `bolt`, `panel_mount`, a located face-mate /
/// coaxial seat) may be withdrawn along EITHER direction of ANY of its connectors' mate
/// axes ([`both_ways_axes`]) — removable when one of them is certified clear — so the
/// verdict depends neither on a connector's operand order nor on which connector reached
/// the member first; a retained joint's partner, a lock collar and a bayonet keep their
/// parent connector's one motion (the reverse of
/// [`crate::assembly::located_withdrawal_axis`]); a legacy-placed member keeps `+Z` and the
/// pure-translation soundness guard (a rotated legacy placement — a gear phase, a bayonet
/// twist — is `Indeterminate`, exactly as before).
///
/// DISASSEMBLY greedy: starting from the fully assembled state, repeatedly REMOVE the
/// first member (member order, preferring one no remaining member depends on) whose
/// straight withdrawal is clear of every member still present; the reverse of that
/// removal sequence is the insertion order. With fixed withdrawal directions (a fixed SET
/// per member) removal only ever frees space, so the greedy is complete and its verdict
/// unique — "seat the coil, then close the
/// cover" is found whatever order the members were written in (an insertion-greedy
/// that places the cover first would strand the coil). Each step's sweep is checked
/// against exactly the members present when that part is inserted, so a found order
/// is verified step by step. Retraction per member = the whole assembly's measured
/// extent along its axis + [`RETRACTION_MARGIN_MM`]; an unmeasurable box (no kernel)
/// is `Indeterminate`, never a pass.
///
/// A screwed part the view could not turn (`W0771`) makes the outcome INDETERMINATE
/// ([`fold_untraced`]).
fn solve_order_located(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
    search: OrderSearch,
    seed_trials: bool,
) -> InsertionOrder {
    let mut untraced = Vec::new();
    let mut solve = |apart: bool, backend: &mut _| {
        solve_order_located_on(
            design,
            graph,
            solved,
            backend,
            uncertified,
            (search, seed_trials),
            apart,
            &mut untraced,
        )
    };
    let mut order = solve(false, backend);
    // The search with springs has no way back to a bought part that has to go on later than its
    // part ([`aboard`]): it is asked again, with a step for each of them.
    let springs = !design.spring_sites.is_empty();
    if springs && !order.is_ordered() && Aboard::read(design, graph).any() {
        let with_steps = solve(true, backend);
        if with_steps.is_ordered() {
            order = with_steps;
        }
    }
    fold_untraced(design, graph.parts.len(), order, &untraced)
}

/// [`solve_order_located`] before its [`fold_untraced`]: its lowering records the screwed
/// parts the view could not turn in `untraced`. `apart`: every bought part has a step of its own.
#[allow(clippy::too_many_arguments)]
fn solve_order_located_on(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
    (search, seed_trials): (OrderSearch, bool),
    apart: bool,
    untraced: &mut Vec<crate::mechanism::UntracedTurn>,
) -> InsertionOrder {
    let n = graph.parts.len();
    let indeterminate = |detail: String| InsertionOrder {
        outcome: OrderOutcome::Indeterminate,
        blocked: (0..n).collect(),
        chain_diagnostics: if design.spring_sites.is_empty() {
            Vec::new()
        } else {
            crate::spring_mount::unavailable(design, solved, graph, &detail)
        },
        detail,
        ..Default::default()
    };
    let hinges = crate::part_plan::hinge_prints(design, graph);
    if !hinges.is_empty() {
        return crate::spring::flexure::mount::order(design, graph, solved, &hinges, backend);
    }
    let spring_poses = crate::spring_pose::resolve_poses(design, graph, solved);
    let with_springs = !spring_poses.elements.is_empty()
        || !spring_poses.general.is_empty()
        || !spring_poses.diagnostics.is_empty();
    let placements = match lower_with_placements_with_warnings(design, backend) {
        Ok(l) => {
            *untraced = l.untraced;
            l.placements
        }
        Err(diags) => {
            return indeterminate(
                diags
                    .first()
                    .map(|d| format!("geometry could not be built: {}", d.message))
                    .unwrap_or_else(|| "geometry could not be built".to_string()),
            );
        }
    };
    let t_order = std::time::Instant::now();
    let parents = crate::assembly::parent_edges(graph);
    // Withdrawal axis per member (ground: none).
    let mut axes: Vec<[f64; 3]> = vec![[0.0, 0.0, 1.0]; n];
    for (m, axis) in axes.iter_mut().enumerate().skip(1) {
        // A bayonet parent's twist cannot be a straight withdrawal — located or not:
        // only straight translation is swept here, so the twist motion is unchecked.
        let bayonet_parent = parents[m]
            .and_then(|ei| graph.edges.get(ei))
            .and_then(|e| design.connectors.get(e.connector))
            .is_some_and(|c| matches!(c.kind, ConnectorKind::Bayonet { .. }));
        if let Some(a) =
            crate::assembly::located_withdrawal_axis(design, graph, solved, &parents, m)
        {
            if bayonet_parent {
                return indeterminate(format!(
                    "insertion order is indeterminate: part #{m} is locked by a bayonet twist, \
                     and only a straight withdrawal along its mate axis is checked (the twist \
                     motion is not swept); not silently reported as assemblable"
                ));
            }
            *axis = a;
            continue;
        }
        // A legacy-placed member: the `+Z` drop is only sound for a pure translation.
        let rotated = solved
            .placement(m)
            .is_some_and(|tf| !(tf.is_finite() && tf.rotation_is_identity()));
        if bayonet_parent || rotated {
            return indeterminate(format!(
                "insertion order is indeterminate: part #{m} has a non-pure-translation \
                 legacy placement (a rotation or a bayonet twist), so a straight +Z insertion \
                 is not sound; not silently reported as assemblable"
            ));
        }
    }
    let mut handles: Vec<Handle> = Vec::with_capacity(n);
    let mut boxes: Vec<crate::geom::BBox> = Vec::with_capacity(n);
    for part in &graph.parts {
        let Some(h) = placement_of(&placements, part.shape) else {
            return indeterminate(
                "insertion order is indeterminate: a member did not lower to a measurable \
                 solid"
                    .to_string(),
            );
        };
        let Ok(b) = backend.measure_bbox(h) else {
            return indeterminate(
                "insertion order is indeterminate: a member's bounding box could not be \
                 measured (no kernel?), so the retracted start cannot be established; not \
                 silently reported as assemblable"
                    .to_string(),
            );
        };
        handles.push(h);
        boxes.push(b);
    }
    // What is bought and fixed to a part goes along with it ([`aboard`]).
    let mut aboard = Aboard::read(design, graph);
    if apart {
        aboard = aboard.all_apart(design, graph);
    }
    let of_members: Vec<Option<Handle>> = handles.iter().copied().map(Some).collect();
    let hardware = hardware::hardware(design, graph, solved, &of_members, backend);
    if let Some(none) = hardware::out_of_reach(design, graph, &hardware, &aboard) {
        return none;
    }
    if let Err(e) = aboard.bolt_together(&hardware, (&mut handles, &mut boxes), backend) {
        return indeterminate(format!(
            "insertion order is indeterminate: a bought part with its bolts could not be built \
             ({}); not silently reported as assemblable",
            e.message
        ));
    }
    // RETAINED JOINTS (W5): a member withdrawn through its parent JOINT moves the way
    // that joint is assembled — a keyed joint turns to its assembly pose first (the
    // turn itself swept against every present part), a snap joint passes its partner's
    // hooks through the CERTIFIED interference region only (OV3).
    // W5c: a locked joint's COLLAR withdraws DOWN the joint axis to its parked position
    // only (it is captive) through its certified detent, and while it is present (locked)
    // the joint's two parts cannot be withdrawn (the fingers cannot spread).
    // W6b: a ride's chain is never withdrawn part by part here (`ride_assembly` proves its
    // open assembly): its members' joint motions, snaps and collar slides are not built.
    // (What a link carries is taken off it, on the bench, like a part of the structure.)
    let links = crate::ride_assembly::chain_links(design, graph);
    let chain = links.concat();
    let slides = crate::joint::lock_slides(design, graph, solved);
    let (collars, slides): (Vec<_>, Vec<_>) =
        (slides.into_iter()).partition(|sl| chain.contains(&sl.lock));
    let collars: Vec<usize> = collars.iter().map(|sl| sl.lock).collect();
    let mut skip = vec![false; n];
    let its_own = links.iter().filter_map(|link| link.first());
    for &m in its_own.chain(&collars) {
        if let Some(x) = skip.get_mut(m) {
            *x = true;
        }
    }
    for sl in &slides {
        if let Some(a) = axes.get_mut(sl.lock) {
            *a = sl.axis;
        }
    }
    let mut motions = joint_motions(
        design,
        graph,
        solved,
        &parents,
        &handles,
        backend,
        uncertified,
        &skip,
    );
    let mut extra = extra_snaps(
        design,
        graph,
        solved,
        &parents,
        &axes,
        &handles,
        backend,
        uncertified,
        &skip,
    );
    for (i, sl) in slides.iter().enumerate() {
        // One collar part may lock several sockets of one receiver (a figure-8 lock): its
        // slide passes every one of their detents — carve them all (a lock spanning two
        // receivers keeps the last one's, so the other still collides: never a bypass).
        let base = slides[..i]
            .iter()
            .rev()
            .find(|p| p.lock == sl.lock && p.receiver == sl.receiver)
            .and_then(|_| match motions.get(sl.lock) {
                Some(JointMotion::Snap {
                    carved_partner: Some(c),
                    ..
                }) => Some(*c),
                _ => None,
            })
            .unwrap_or(handles[sl.receiver]);
        let carved = design
            .joints
            .get(sl.joint)
            .and_then(|spec| crate::joint::carve_detent(spec, &sl.frame, base, backend));
        if let Some(m) = motions.get_mut(sl.lock) {
            *m = JointMotion::Snap {
                partner: sl.receiver,
                carved_partner: carved,
                carved_self: None,
            };
        }
        for b in sl.blocks {
            if let Some(x) = extra.get_mut(b) {
                x.locked_by.push(sl.lock);
            }
        }
    }
    let project = |b: &crate::geom::BBox, d: [f64; 3]| -> (f64, f64) {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &x in &[b.min[0], b.max[0]] {
            for &y in &[b.min[1], b.max[1]] {
                for &z in &[b.min[2], b.max[2]] {
                    let p = x * d[0] + y * d[1] + z * d[2];
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
        }
        (lo, hi)
    };
    // (A part leaves with what is aboard it.)
    let reach = aboard.reach(&boxes);
    // Each member's retraction: the whole assembly's extent along its axis + the margin
    // (over EVERY member's box, present or not). A maneuver that moves a cluster changes
    // the extent: [`apply_move`] refreshes it then — every member's but a lock collar's,
    // whose retraction is its slide travel (constant).
    let mut retractions: Vec<f64> = (0..n)
        .map(|m| {
            let d = axes[m];
            let (lo, _) = project(&reach[m], d);
            let far = boxes
                .iter()
                .map(|b| project(b, d).1)
                .fold(f64::NEG_INFINITY, f64::max);
            (far - lo).max(0.0) + RETRACTION_MARGIN_MM
        })
        .collect();
    // The slide: the first collar's travel; a longer one of the same part is swept too.
    let mut slid = vec![false; n];
    for sl in &slides {
        if let Some(r) = retractions.get_mut(sl.lock) {
            *r = if slid[sl.lock] {
                r.max(sl.travel)
            } else {
                sl.travel
            };
            slid[sl.lock] = true;
        }
    }
    // The candidate withdrawals: a member held only by straight mates (`glue`, `nest`,
    // `bolt`, …) may leave along EITHER direction of ANY of its connectors' mate axes
    // ([`both_ways_axes`]) — so neither a connector's operand order nor which connector
    // reached it first decides its axis; every other member keeps its one parent axis
    // (a retained joint's motion, a lock collar's slide, a legacy `+Z` drop).
    // (Of a chain only what a link carries is taken off it, on the bench.)
    let mut both_ways = vec![false; n];
    let mut cands: Vec<Vec<Candidate>> = (0..n)
        .map(|m| {
            let dirs = (m > 0 && !skip[m] && !slid[m])
                .then(|| both_ways_axes(design, graph, solved, &boxes, m))
                .flatten();
            match dirs {
                Some(dirs) => {
                    both_ways[m] = true;
                    dirs.into_iter()
                        .map(|axis| {
                            let (lo, _) = project(&reach[m], axis);
                            let far = boxes
                                .iter()
                                .map(|b| project(b, axis).1)
                                .fold(f64::NEG_INFINITY, f64::max);
                            Candidate {
                                axis,
                                retraction: (far - lo).max(0.0) + RETRACTION_MARGIN_MM,
                                pre: None,
                            }
                        })
                        .collect()
                }
                None => vec![Candidate {
                    axis: axes[m],
                    retraction: retractions[m],
                    pre: None,
                }],
            }
        })
        .collect();
    let retraction_from = |b: &BBox, w: [f64; 3]| {
        let (lo, _) = project(b, w);
        let far = boxes
            .iter()
            .map(|b| project(b, w).1)
            .fold(f64::NEG_INFINITY, f64::max);
        (far - lo).max(0.0) + RETRACTION_MARGIN_MM
    };
    let straight_on = |cands: &mut Vec<Candidate>, m: usize, w: [f64; 3]| {
        let same = |c: &Candidate| c.pre.is_none() && fastener_path::dot(c.axis, w) > 1.0 - 1e-9;
        if !cands.iter().any(same) {
            cands.push(Candidate {
                axis: w,
                retraction: retraction_from(&reach[m], w),
                pre: None,
            });
        }
    };
    // (What a link carries goes on where that leads it, however it stands in the track.)
    for link in &links {
        let Some((&base, carried)) = link.split_first() else {
            continue;
        };
        let carried: Vec<usize> = carried.iter().copied().filter(|&m| both_ways[m]).collect();
        if carried.is_empty() {
            continue;
        }
        let leads = links::leads(backend, handles[base]);
        for &m in &carried {
            let ways = leads.iter();
            ways.for_each(|&w| straight_on(&mut cands[m], m, w));
        }
    }
    // Printed screws: each hole part with the region its screw's THREAD engages cut away
    // (the thread turns in through it; the region is fixed to the hole part, so the same
    // cut serves either one moving). Only the thread: the region leaves out every place the
    // screw's other material takes on its way (`mechanism::thread_exemption`), so a groove
    // filled up still meets the hole's thread — on the way OUT that is below its top, on the
    // way DEEPER through the hole above its bottom (its own cut; none when that material
    // covers the whole zone). When that material cannot be bounded nothing is exempted (the
    // pair is judged against the whole hole part — never an order passed on an overlap not
    // proven to be the thread's).
    // Every screw's regions first, then all the cuts at once ([`GeometryBackend::booleans`]:
    // exactly the shapes of the calls made one by one — each cut reads only the hole part
    // and its region).
    let mut exempt = Vec::new();
    for e in &graph.edges {
        let is_screw = design
            .connectors
            .get(e.connector)
            .is_some_and(|c| c.kind.screw().is_some());
        if !is_screw || e.a >= n || e.b >= n {
            continue;
        }
        let Some(ex) =
            crate::mechanism::thread_exemption(design, graph, solved, backend, e.connector)
        else {
            continue;
        };
        if ex.unbounded.is_some() {
            continue;
        }
        let Some(frame) = design
            .connectors
            .get(e.connector)
            .and_then(|c| crate::assembly::world_interface_frame(design, graph, solved, c.a, e.a))
        else {
            continue;
        };
        // The deeper region's own cut, when it is not the way-out one.
        let deeper = ex.deeper.map(|r| (r != ex.region).then_some(r));
        exempt.push((e, frame, ex.region, deeper));
    }
    let mut jobs = Vec::new();
    for &(e, _, region, deeper) in &exempt {
        jobs.push((crate::geom::BooleanOp::Cut, handles[e.a], region));
        if let Some(Some(r)) = deeper {
            jobs.push((crate::geom::BooleanOp::Cut, handles[e.a], r));
        }
    }
    let mut cuts = backend.booleans(&jobs).into_iter();
    let mut screw_cuts = Vec::new();
    for (e, frame, _, deeper) in exempt {
        let out = cuts.next();
        let deeper_cut = match deeper {
            Some(Some(_)) => cuts.next(),
            _ => None,
        };
        let Some(Ok(c)) = out else {
            continue;
        };
        let out = (c, member_box(backend, c));
        let deeper = match deeper {
            Some(None) => Some(out),
            Some(Some(_)) => deeper_cut
                .and_then(Result::ok)
                .map(|c| (c, member_box(backend, c))),
            None => None,
        };
        screw_cuts.push(ScrewCut {
            connector: e.connector,
            hole: e.a,
            screw: e.b,
            axis: frame.z_axis(),
            origin: frame.trans,
            out,
            deeper,
        });
    }
    // Mechanism designs: every both-ways member may also leave on an L-shaped path — first
    // along one of its mate axes by its own extent + 2 mm (out of what it sits in), then
    // along any world axis across it, or along a horizontal diagonal. Existing designs keep
    // their straight candidates only.
    let mut diag_from: Vec<usize> = cands.iter().map(Vec::len).collect();
    if crate::mounting::applies(design) {
        let spring_seats: std::collections::BTreeSet<_> = spring_poses
            .elements
            .iter()
            .map(|s| s.members)
            .chain(spring_poses.general.iter().map(|s| s.members))
            .flat_map(|m| [m.a, m.b])
            .collect();
        for m in 1..n {
            if !both_ways[m] || spring_seats.contains(&m) {
                continue;
            }
            // The world axes as straight withdrawals too (a part whose connectors are all
            // gone still drops out downward).
            for w in WORLD {
                straight_on(&mut cands[m], m, w);
            }
            // First legs: along every straight axis (mate axes and world axes) by the part's
            // own extent + 2 mm; second legs: the world axes across it — then the four
            // horizontal diagonals. A part out of its seat may be carried off sideways at 45°
            // past what both axis-aligned legs run into (a screw under two overhanging funnel
            // walls, with a flange tower beyond either straight way out). The diagonal legs
            // come after every axis-aligned candidate, so a part that leaves on one keeps it.
            let straight: Vec<Candidate> = cands[m].clone();
            for (tier, second) in [&WORLD[..], &DIAGONALS[..]].into_iter().enumerate() {
                if tier == 1 {
                    diag_from[m] = cands[m].len();
                }
                for c in &straight {
                    let (lo0, hi0) = project(&reach[m], c.axis);
                    let l = (hi0 - lo0).max(0.0) + 2.0;
                    let corner = shifted_box(&reach[m], c.axis, l);
                    for &w in second {
                        let dot = w[0] * c.axis[0] + w[1] * c.axis[1] + w[2] * c.axis[2];
                        if dot.abs() > 0.99 {
                            continue;
                        }
                        cands[m].push(Candidate {
                            axis: w,
                            retraction: retraction_from(&corner, w),
                            pre: Some((c.axis, l)),
                        });
                    }
                }
            }
        }
    }
    // The hardware, each piece an item with an index after the members' ([`hardware`]).
    let mut items = Vec::with_capacity(hardware.len());
    for built in hardware::items(
        design,
        graph,
        solved,
        &hardware,
        (&handles, &boxes),
        &aboard,
        backend,
    ) {
        // (An unmeasured one keeps its index, and is never in.)
        let (item, solid, ways) = match built {
            Some((item, solid, ways)) => (Some(item), solid, ways),
            None => (None, (handles[0], boxes[0]), Vec::new()),
        };
        items.push(item);
        handles.push(solid.0);
        boxes.push(solid.1);
        diag_from.push(ways.len());
        cands.push(ways);
        slid.push(false);
        both_ways.push(true);
        motions.push(JointMotion::Straight);
        extra.push(ExtraSnaps::default());
    }
    let mut geom = LocatedGeom {
        design,
        graph,
        items,
        aboard,
        sboxes: boxes.iter().map(trusted_box).collect(),
        handles,
        boxes,
        cands,
        slid,
        diag_from,
        both_ways,
        motions,
        extra,
        coax: CoaxialPairs::new(design, graph),
        screw_cuts,
        sweeps: SweepMemo::default(),
        plans: PlanMemo::default(),
        resolves: ResolveMemo::default(),
        corner_meshes: CornerMeshes::default(),
        pieces: Default::default(),
    };
    if with_springs {
        return solve_spring_order(&mut geom, solved, spring_poses, hardware, backend);
    }
    crate::ride_assembly::note(
        &format!("insertion order: setup ({n} members, joint motions, collar slides)"),
        t_order,
    );
    let names = crate::assembly::member_display_names(design, graph);
    let mut judge = Judge::new(&geom, search);
    // What is in: every member, and the hardware that joins a mounted one.
    let everything: Vec<bool> = (0..geom.handles.len())
        .map(|x| x < n || geom.item(x).is_some_and(|i| !i.mounted.is_empty()))
        .collect();
    let mut state = Dismantling::new(graph, &parents, everything);
    // The certified withdrawal direction of every member taken out (for the mounting
    // instructions: it goes in along the opposite direction).
    let mut chosen: Vec<Option<[f64; 3]>> = vec![None; n];
    let mut chosen_pre: Vec<Option<([f64; 3], f64)>> = vec![None; n];
    let mut maneuvers: Vec<Maneuver> = Vec::new();
    let mut rigid_paths = BTreeMap::new();
    let mut threadings: BTreeMap<usize, threading::Threading> = BTreeMap::new();
    let mut subassemblies = Vec::new();
    // Whether something could not be measured with every bought part on its part ([`aboard`]).
    let mut unsure_aboard = false;
    // The parts that lost their hold when another one was threaded out, each with that one.
    let mut left_behind: Vec<(usize, usize)> = Vec::new();
    let clusters = crate::retention::rigid_clusters(design, graph);
    // ENVIRONMENT geometry (`reference(…)`, imports) is not mounted. What stands about (the field,
    // the workpieces) is absent from the search and the order; what is fixed to a part is there
    // with that part and has no step of its own ([`aboard`]).
    for m in 1..n {
        if geom.aboard.stands(m) {
            state.leave_out(m);
        } else if geom.aboard.goes_along(m) {
            state.no_step(m);
        }
    }
    // W6b: a ride's chain is assembled OPEN (snapped together one joint at a time, laid
    // into the track, closed by one snap — `ride_assembly`), never part by part in its
    // closed pose: its links and the parts they carry go in LAST, in chain order, and this
    // search orders the structure without them. What is bolted to a link goes on with its
    // bolts while the link is still on the bench.
    let mut chain_stuck: Vec<(Status, StuckHardware)> = Vec::new();
    // A bolt into a reference goes in when the chain is where it stays.
    let on_chain: Vec<usize> = (chain.iter().rev().copied())
        .filter(|&m| state.present[m])
        .collect();
    for h in geom.holding(&on_chain, &state.present) {
        if !geom.item(h).is_some_and(hardware::Item::waits) {
            continue;
        }
        match judge.first_clear(&geom, backend, h, &state.present) {
            Some(way) => state.take_hardware(&geom, h, way, 0),
            None => {
                let all = state.present.clone();
                chain_stuck.extend(cannot_leave(&geom, &mut judge, backend, h, &all));
                state.present[h] = false;
            }
        }
    }
    let mut shut_in: Vec<(Status, String)> = Vec::new();
    for link in links.iter().rev() {
        let on_it = geom.steps(&state.present).into_iter();
        let on_it: Vec<usize> = on_it.filter(|m| link.contains(m)).collect();
        let Some(&base) = link.first().filter(|l| on_it.contains(l)) else {
            continue;
        };
        let unit = geom.with_hardware(&on_it, &state.present);
        let of_unit = unit.iter().copied();
        let hardware: Vec<usize> = of_unit.filter(|&x| geom.item(x).is_some()).collect();
        for &h in &hardware {
            chain_stuck.extend(hits_the_chain(&geom, backend, h, &unit, &chain));
        }
        // (One that cannot be put together says enough; one that is not decided does not.)
        let mut found = links::OnTheLink::default();
        if !shut_in.iter().any(|(st, _)| *st == Status::Fail) {
            let of_link = (base, &unit[..], &collars[..]);
            found = links::take_apart(&mut geom, solved, &mut judge, backend, of_link);
        }
        // What only hangs on its link is told with the link: where nothing is bolted there, nor led
        // on round a corner, no step has to come before another.
        if !(hardware.is_empty() && found.paths.is_empty() && found.steps.is_empty()) {
            let pieces = found.off;
            take_off_the_bench(&geom, &mut state, pieces, 0, &mut chosen, &mut chosen_pre);
        }
        rigid_paths.extend(found.paths);
        chain_stuck.extend(found.stuck);
        shut_in.extend(found.shut_in);
        for h in hardware {
            state.present[h] = false;
        }
        for m in on_it.into_iter().rev().filter(|&m| m != base) {
            if state.present[m] {
                state.take(&geom, m, None);
            }
        }
        state.take(&geom, base, None);
    }
    loop {
        // A panel nut whose part is out lies loose in its room: it follows at once, so that in
        // the mounting order it goes in right before that part.
        let loose = geom.hardware().find_map(|h| {
            (state.present[h] && geom.loose(h, &state.present))
                .then(|| judge.first_clear(&geom, backend, h, &state.present))?
                .map(|way| (h, way))
        });
        if let Some((h, way)) = loose {
            state.take_hardware(&geom, h, way, maneuvers.len());
            continue;
        }
        let remaining: Vec<usize> = geom.steps(&state.present);
        let fitted = geom.hardware().any(|h| state.present[h]);
        if remaining.is_empty() && !fitted {
            state.settle(&geom, &mut judge, backend);
            let (order, mut hardware_steps) = state.mounted();
            // Found taking the machine apart, listed in mounting order.
            subassemblies.reverse();
            let mut detail = order_detail(&order_excluding_ground(&order));
            let mut outcome = OrderOutcome::Ordered;
            let mut chain_diagnostics = Vec::new();
            let mut chain_ways = Vec::new();
            crate::ride_assembly::note("insertion order: the structure", t_order);
            if crate::ride_assembly::profiling() {
                eprintln!("[assembly-profile] {}", crate::collide::stats::summary());
            }
            if !chain.is_empty() {
                let mut lines = Vec::new();
                let (checked, last) =
                    match chain_assemblies(&geom, solved, &placements, &mut judge, backend) {
                        Ok(found) => found,
                        Err(e) => {
                            outcome = OrderOutcome::Indeterminate;
                            lines.push(format!(
                                "the ride's chain could not be measured past the structure's \
                             hardware ({})",
                                e.message
                            ));
                            (Vec::new(), Vec::new())
                        }
                    };
                for (h, way) in last {
                    // (It goes in after the chain it would be in the way of.)
                    let Some(connector) = geom.item(h).map(|i| i.connector) else {
                        continue;
                    };
                    if let Some(at) = hardware_steps.iter().position(|s| s.connector == connector) {
                        let mut step = hardware_steps.remove(at);
                        let c = geom.cands[h][way];
                        step.after = order.len();
                        step.legs = c.pre.into_iter().chain([(c.axis, c.retraction)]).collect();
                        hardware_steps.push(step);
                    }
                }
                for ca in checked {
                    lines.push(ca.summary(&names));
                    chain_diagnostics.extend(ca.diagnostics(design, &names));
                    chain_ways.extend(ca.way.clone());
                    match ca.status() {
                        Status::Fail => outcome = OrderOutcome::Blocked,
                        Status::Indeterminate if outcome == OrderOutcome::Ordered => {
                            outcome = OrderOutcome::Indeterminate
                        }
                        _ => {}
                    }
                }
                detail = if outcome == OrderOutcome::Ordered {
                    format!("{detail}; {}", lines.join("; "))
                } else {
                    format!(
                        "{} (the rest of the assembly orders: {detail})",
                        lines.join("; ")
                    )
                };
            }
            // What cannot go onto the chain, and hardware nobody could measure: the order found
            // says nothing about them.
            let stuck = chain_stuck.iter().map(|(st, stuck)| (st, &stuck.why));
            for (st, why) in stuck.chain(shut_in.iter().map(|(st, why)| (st, why))) {
                let lead = match st {
                    Status::Fail => "no insertion order",
                    _ => "insertion order is indeterminate",
                };
                detail = format!("{lead}: {why} ({detail})");
                outcome = match (st, outcome) {
                    (_, OrderOutcome::Blocked) | (Status::Fail, _) => OrderOutcome::Blocked,
                    _ => OrderOutcome::Indeterminate,
                };
            }
            if let Some(h) = hardware
                .iter()
                .zip(&geom.items)
                .find_map(|(h, item)| item.is_none().then_some(h))
            {
                detail = unmeasured_detail(h, &detail);
                if outcome == OrderOutcome::Ordered {
                    outcome = OrderOutcome::Indeterminate;
                }
            }
            let ordered = outcome == OrderOutcome::Ordered;
            return InsertionOrder {
                blocked: if ordered { Vec::new() } else { chain.clone() },
                outcome,
                order,
                detail,
                chain_diagnostics: if ordered {
                    Vec::new()
                } else {
                    chain_diagnostics
                },
                withdrawals: chosen,
                maneuvers: maneuvers.clone(),
                withdrawal_pre: chosen_pre,
                rigid_paths,
                subassemblies,
                threadings,
                hardware: if ordered { hardware_steps } else { Vec::new() },
                stuck_hardware: chain_stuck.into_iter().map(|(_, s)| s).collect(),
                chain_ways: if ordered { chain_ways } else { Vec::new() },
                joint_ways: geom.joint_ways(&maneuvers),
                ..Default::default()
            };
        }
        // The first clear LEAF in member order, else the first clear member — each with the
        // hardware that holds it out first.
        let t_pick = std::time::Instant::now();
        let mut stranding: Vec<usize> = Vec::new();
        let mut tried = 0usize;
        let mut steps = vec![false; n];
        remaining.iter().for_each(|&m| steps[m] = true);
        let mut in_order = remaining.clone();
        in_order.sort_by_key(|&m| !geom.bought(m));
        let (pick, mut any_indeterminate) = pick_candidate(
            &in_order,
            |m| match search {
                OrderSearch::Exhaustive => !has_dependents(graph, &parents, &steps, m),
                OrderSearch::Pruned => state.dependents[m] == 0,
            },
            search,
            |m| {
                tried += 1;
                let t_c = std::time::Instant::now();
                let leave = judge.leave(&geom, backend, m, &state.present);
                if leave.strands {
                    stranding.push(m);
                }
                let st = leave.status;
                if t_c.elapsed().as_secs_f64() > 2.0 {
                    crate::ride_assembly::note(&format!("    candidate #{m} ({:?})", st), t_c);
                }
                st
            },
        );
        crate::ride_assembly::note(
            &format!(
                "  structure: withdrew {:?} ({} remaining, {tried} candidates tried)",
                pick,
                remaining.len()
            ),
            t_pick,
        );
        if let Some(m) = pick {
            let way = take_out(&geom, &mut judge, backend, &mut state, m, maneuvers.len());
            chosen[m] = way.map(|c| c.axis);
            chosen_pre[m] = way.and_then(|c| c.pre);
            continue;
        }
        // Hardware is all that keeps something in: it comes out before (goes in after).
        if let Some(h) = judge.in_the_way(&geom, backend, &state.present) {
            if let Some(way) = judge.first_clear(&geom, backend, h, &state.present) {
                state.take_hardware(&geom, h, way, maneuvers.len());
                continue;
            }
        }
        // A bought part that would go on later, and is all that keeps something in.
        let there = (0, &state.present[..]);
        if let Some(m) = aboard::set_apart_where_it_helps(&mut geom, &mut judge, backend, there) {
            state.a_step(m);
            continue;
        }
        // Stuck along every straight way: a `rail_along` carriage threaded out along its
        // path, from an open end (it goes in there when mounting), or a track off its carriage,
        // alone or together with what it still carries. A threading that cannot be
        // decided belongs to THIS state: every later one asks again with the parts still in
        // then, so whatever is still undecided at the end is found there, and nothing older
        // (a carriage out by now, a part gone from its way) explains the parts left.
        let mut thread_unsure: Option<String> = None;
        let mut removal: Option<advanced::Removal> = None;
        if chain.is_empty() && !design.path_rails.is_empty() {
            let t_th = std::time::Instant::now();
            let found = threading::thread_out(
                &geom,
                solved,
                &mut judge,
                backend,
                &state.present,
                &maneuvers,
            );
            crate::ride_assembly::note("  structure: threading along a path", t_th);
            match found {
                threading::Thread::Out(r) => removal = Some(r),
                threading::Thread::Unsure(why) => thread_unsure = Some(why),
                threading::Thread::No => {}
            }
        }
        // (Debug) why is each remaining member stuck: its blocking parts per candidate.
        if removal.is_none() && insertion_debug() {
            for x in (1..state.present.len()).filter(|&x| state.present[x]) {
                eprintln!(
                    "[insertion-debug] #{x}: {}",
                    debug_blockers(backend, &geom, &state.present, x)
                );
            }
        }
        // Stuck: try a MANEUVER — move a free rigid cluster along its free joint direction
        // (lift a hung part off its rest, raise a carriage on its slide) so a part can come
        // out; one move, or a slide's carriage to its end then another move.
        // A found maneuver the backend then cannot apply: why (the order is indeterminate).
        // Only for a mechanism design (`mounting::applies`): its mounting instructions name
        // every maneuver; a legacy design's output names none, so its search stays the
        // straight withdrawals it always was (a part trapped without a hand move stays
        // trapped, never "ordered" by a move the report does not mention).
        let mut unapplied: Option<String> = None;
        if removal.is_none()
            && chain.is_empty()
            && maneuvers.len() < 4 * n
            && crate::mounting::applies(design)
        {
            let t_mv = std::time::Instant::now();
            let hint = maneuvers.last().map(|m: &Maneuver| (m.axis, m.distance));
            let known = judge
                .pruned
                .as_ref()
                .filter(|_| seed_trials)
                .map(|p| p.memos.as_slice());
            let found = find_maneuver(
                design,
                graph,
                solved,
                backend,
                &geom,
                known,
                &state.present,
                &clusters,
                &maneuvers,
                hint,
            );
            crate::ride_assembly::note("  structure: maneuver search", t_mv);
            let found = match found {
                Ok(found) => found,
                Err(why) => {
                    unapplied = Some(format!("a maneuver could not be tried: {why}"));
                    None
                }
            };
            if let Some(moves) = found {
                // What was taken out so far was judged where the parts stand now.
                state.settle(&geom, &mut judge, backend);
                let before = geom.cands.clone();
                let bodies = geom.handles.len();
                let mut moved = vec![false; bodies];
                for mv in moves {
                    if insertion_debug() {
                        eprintln!(
                            "[insertion-debug] maneuver: {} by {:.1}mm along {:?}",
                            member_list(&mv.members),
                            mv.distance,
                            mv.axis.map(|x| (x * 100.0).round() / 100.0)
                        );
                    }
                    if let Err(e) = apply_move(backend, &mut geom, &mv) {
                        unapplied = Some(format!(
                            "moving {} by {:.1}mm failed: {}",
                            member_list(&mv.members),
                            mv.distance,
                            e.message
                        ));
                        break;
                    }
                    for m in geom.with_hardware(&mv.members, &state.present) {
                        moved[m] = true;
                    }
                    maneuvers.push(Maneuver {
                        after_removed: state.removed.len(),
                        ..mv
                    });
                }
                // Only what the move touched is stale: a pair's verdict depends on its two
                // members and the candidate alone (rule 1 of the pruned search), so a pair of
                // two unmoved members along an unchanged candidate keeps its verdict. A
                // candidate changes when the move changed the assembly's extent (its
                // retraction).
                if let Some(Pruned {
                    memos,
                    movers,
                    pending,
                }) = &mut judge.pruned
                {
                    // (A row of what goes along is about the ways of its part.)
                    let row_stale = |k: usize, m: usize| {
                        let lead = geom.aboard.part(m).unwrap_or(m);
                        moved[m] || before[lead].get(k) != geom.cands[lead].get(k)
                    };
                    let stale = |k: usize, m: usize, o: usize| row_stale(k, m) || moved[o];
                    for (k, memo) in memos.iter_mut().enumerate() {
                        for m in 0..bodies {
                            let row = row_stale(k, m);
                            for o in (0..bodies).filter(|&o| row || moved[o]) {
                                memo.clear(m, o);
                            }
                        }
                    }
                    for mv in movers.iter_mut() {
                        *mv = None;
                    }
                    pending.map.retain(|&(k, m, o), _| !stale(k, m, o));
                }
                if unapplied.is_none() {
                    continue;
                }
            }
        }
        let mut no_path = advanced::NoPath::NotSearched;
        if removal.is_none() && chain.is_empty() && unapplied.is_none() {
            let mark = backend.arena_mark();
            let moved: Vec<bool> = (0..n)
                .map(|m| maneuvers.iter().any(|mv| mv.members.contains(&m)))
                .collect();
            let found = advanced::RigidAssembly {
                geom: &geom,
                solved,
                base: 0,
                present: &state.present,
                moved: &moved,
            }
            .withdraw(&mut judge, backend)
            .map_err(|why| no_path = why);
            if let Err(e) = backend.arena_truncate(mark) {
                unapplied = Some(e.message);
            } else {
                removal = found.ok();
            }
        }
        if let Some(out) = removal {
            let base = out.base;
            let displaced = maneuvers.len();
            for (h, way) in out.first {
                state.take_hardware(&geom, h, way, displaced);
            }
            if !out.bench.is_empty() {
                let members = out.bench.iter().rev().filter_map(|p| match p {
                    Piece::Member(m, _) => Some(*m),
                    Piece::Hardware(..) => None,
                });
                subassemblies.push(Subassembly {
                    members: std::iter::once(base).chain(members).collect(),
                    axis: [0.0; 3],
                });
            }
            rigid_paths.extend(out.path.map(|path| (base, path)));
            threadings.extend(out.threadings);
            left_behind.extend(out.left.into_iter().map(|k| (k, base)));
            take_off_the_bench(
                &geom,
                &mut state,
                out.bench,
                displaced,
                &mut chosen,
                &mut chosen_pre,
            );
            state.take(&geom, base, None);
            continue;
        }
        // Nothing more leaves with this hardware in: what can come out of it does, and
        // everything is tried again.
        let mut freed = false;
        while let Some((h, way)) = geom.hardware().find_map(|h| {
            state.present[h]
                .then(|| judge.first_clear(&geom, backend, h, &state.present))?
                .map(|way| (h, way))
        }) {
            state.take_hardware(&geom, h, way, maneuvers.len());
            freed = true;
        }
        if freed {
            continue;
        }
        // A part turned out of its nut although that cannot follow yet: what the part keeps in
        // may open the nut's way.
        if let Some(&m) = stranding.iter().min() {
            let way = take_out(&geom, &mut judge, backend, &mut state, m, maneuvers.len());
            chosen[m] = way.map(|c| c.axis);
            chosen_pre[m] = way.and_then(|c| c.pre);
            continue;
        }
        if let Some((h, lead, path)) = advanced::hardware_path(&geom, backend, &state.present) {
            state.take_hardware_along(&geom, h, lead, path, maneuvers.len());
            continue;
        }
        any_indeterminate |=
            hardware_status(&geom, &mut judge, backend, &state.present) == Status::Indeterminate;
        // Nothing gets out with the bought parts on theirs: every one is a part like the others
        // from here on, and everything is tried once more.
        if thread_unsure.is_none() && unapplied.is_none() {
            let apart = aboard::set_all_apart(&mut geom, &mut judge, &state.present);
            if !apart.is_empty() {
                apart.into_iter().for_each(|m| state.a_step(m));
                unsure_aboard |= any_indeterminate;
                continue;
            }
        }
        any_indeterminate |= unsure_aboard;
        let stuck = stuck_hardware(&geom, &mut judge, backend, &state.present);
        // (Profiling only: time the chain's assembly anyway — its verdict is not used.)
        if crate::ride_assembly::profiling() && !chain.is_empty() {
            crate::ride_assembly::note("insertion order: the structure (blocked)", t_order);
            let t_chain = std::time::Instant::now();
            let _ = crate::ride_assembly::check(design, graph, solved, &placements, backend);
            crate::ride_assembly::note("  (profiling) the chain's assembly", t_chain);
        }
        if crate::ride_assembly::profiling() {
            eprintln!("[assembly-profile] {}", crate::collide::stats::summary());
        }
        // Bare parts are threaded before units: what is stuck without the carriage that held it might
        // have come out with it.
        let bereft = left_behind.iter().find(|(k, _)| state.present[*k]);
        let thread_unsure = thread_unsure.or(bereft.map(|(k, base)| {
            format!(
                "#{k} was held by #{base}, which was threaded out without it; whether the two go in \
                 together, as one unit, is not searched"
            )
        }));
        // Only the ground is a confirmed prefix: the removed parts go in LAST.
        let order = vec![0usize];
        let (outcome, detail) = if let Some(why) = unapplied {
            (
                OrderOutcome::Indeterminate,
                format!(
                    "insertion order is indeterminate: parts {} could only come out after a \
                     maneuver that could not be applied ({why}); not silently reported as \
                     assemblable",
                    member_list(&remaining)
                ),
            )
        } else if let Some(why) = thread_unsure {
            (
                OrderOutcome::Indeterminate,
                format!(
                    "insertion order is indeterminate: parts {} could not be confidently \
                     withdrawn: {why}; not silently reported as assemblable",
                    member_list(&remaining)
                ),
            )
        } else if any_indeterminate {
            (
                OrderOutcome::Indeterminate,
                format!(
                    "insertion order is indeterminate: parts {} could not be confidently \
                     withdrawn (some sample overlap could not be measured — e.g. no kernel); \
                     not silently reported as assemblable",
                    member_list(&remaining)
                ),
            )
        } else {
            // Name the parts a simultaneous snap press keeps out (W6b closed chains).
            let pressed: Vec<String> = remaining
                .iter()
                .filter_map(|&m| {
                    geom.extra[m]
                        .press_detail(&state.present)
                        .map(|d| format!("#{m} {d}"))
                })
                .collect();
            let trapped = if remaining.is_empty() {
                "no insertion order".to_string()
            } else {
                format!(
                    "no insertion order: parts {} are trapped — none can be withdrawn along a \
                     mate axis without colliding with the others{}{}",
                    member_list(&remaining),
                    match no_path {
                        advanced::NoPath::NotSearched => "",
                        advanced::NoPath::NoneFound => {
                            ", and a bounded search for a path with turns found no way out"
                        }
                        advanced::NoPath::NotOnTheBench => {
                            ", and the group that has a way out cannot be put together on its own"
                        }
                        advanced::NoPath::LimitReached => {
                            ", and the search for a path with turns reached its work limit without \
                             finding a way out"
                        }
                    },
                    if pressed.is_empty() {
                        String::new()
                    } else {
                        format!(
                            " (pressing several snap joints at once needs more than the joints \
                             allow: {}; raise `max_insert` or let the parts snap one joint at a \
                             time)",
                            pressed.join(", ")
                        )
                    }
                )
            };
            (OrderOutcome::Blocked, trapped)
        };
        let detail = stuck
            .iter()
            .fold(detail, |detail, s| format!("{detail}; {}", s.why));
        return InsertionOrder {
            outcome,
            order,
            blocked: remaining,
            detail,
            stuck_hardware: stuck,
            ..Default::default()
        };
    }
}

/// Take member `m` out, the hardware it waits for first ([`Judge::leave`]): its way.
fn take_out(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    state: &mut Dismantling<'_>,
    m: usize,
    displaced: usize,
) -> Option<Candidate> {
    for h in judge.leave(geom, backend, m, &state.present).first {
        if let Some(way) = judge.first_clear(geom, backend, h, &state.present) {
            state.take_hardware(geom, h, way, displaced);
        }
    }
    let way = judge.first_clear(geom, backend, m, &state.present);
    state.take(geom, m, way);
    way.map(|k| geom.cands[m][k])
}

/// Take the pieces of a group on the bench off it, in this order, each along its way.
fn take_off_the_bench(
    geom: &LocatedGeom<'_>,
    state: &mut Dismantling<'_>,
    pieces: Vec<Piece>,
    displaced: usize,
    chosen: &mut [Option<[f64; 3]>],
    chosen_pre: &mut [Option<([f64; 3], f64)>],
) {
    for piece in pieces {
        match piece {
            Piece::Member(m, way) => {
                let way = way.map(|k| geom.cands[m][k]);
                chosen[m] = way.map(|c| c.axis);
                chosen_pre[m] = way.and_then(|c| c.pre);
                state.take(geom, m, None);
            }
            Piece::Hardware(h, way) => {
                state.take_bench_hardware(geom, h, way, displaced);
            }
        }
    }
}

/// The chains' assemblies, and the hardware `(item, way)` that goes in after them.
type ChainsAndLast = (
    Vec<crate::ride_assembly::ChainAssembly>,
    Vec<(usize, usize)>,
);

/// The ride chains' assemblies ([`crate::ride_assembly::check`]) into a structure with its
/// hardware in. Where that does not work, the hardware that still goes in with the chain in
/// place is left out, and goes in last.
fn chain_assemblies(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    placements: &Placements,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<ChainsAndLast> {
    let check = |judge: Option<&mut Judge>, backend: &mut _| -> GeometryResult<ChainsAndLast> {
        let everything: Vec<bool> = (0..geom.handles.len())
            .map(|x| x < geom.graph.parts.len() || geom.item(x).is_some())
            .collect();
        let chain = crate::ride_assembly::chain_members(geom.design, geom.graph);
        let last: Vec<(usize, usize)> = match judge {
            None => Vec::new(),
            Some(judge) => geom
                .hardware()
                .filter(|&h| {
                    geom.item(h)
                        .is_some_and(|i| !i.mounted.iter().any(|m| chain.contains(m)))
                })
                .filter_map(|h| Some((h, judge.first_clear(geom, backend, h, &everything)?)))
                .collect(),
        };
        // (What goes in when the chain is where it stays is not in its way either.)
        let waits = |h: &usize| {
            geom.item(*h)
                .is_some_and(|i| i.waits() && i.mounted.iter().any(|m| chain.contains(m)))
        };
        let mut early = everything.clone();
        let late = last.iter().map(|x| x.0);
        for h in late.chain(geom.hardware().filter(waits)) {
            early[h] = false;
        }
        let fitted = hardware::on_members(
            geom.design,
            geom.graph,
            placements.clone(),
            &geom.standing_fittings(&early),
            backend,
        )?;
        let checked =
            crate::ride_assembly::check(geom.design, geom.graph, solved, &fitted, backend);
        Ok((checked, last))
    };
    let passes =
        |c: &[crate::ride_assembly::ChainAssembly]| c.iter().all(|a| a.status() == Status::Pass);
    let first = check(None, backend)?;
    if passes(&first.0) || geom.hardware().is_empty() {
        return Ok(first);
    }
    // (Less is in the way then: what is still wrong is what keeps the chain out.)
    let second = check(Some(judge), backend)?;
    Ok(if second.1.is_empty() { first } else { second })
}

/// `detail`, and that hardware `h` could not be measured, so nothing is proven about it.
fn unmeasured_detail(h: &hardware::Hardware, detail: &str) -> String {
    format!(
        "insertion order is indeterminate: {}; not silently reported as assemblable ({detail})",
        h.unknown()
    )
}

/// Backtrack over located withdrawals, keeping a straight approach for
/// spring closure. Branches with a certified path can still dead-end later.
/// A failed subset is reusable because each remaining member and installed
/// spring is in its original seated pose.
fn solve_spring_order(
    geom: &mut LocatedGeom<'_>,
    solved: &SolveResult,
    poses: crate::spring_pose::PoseSet,
    hardware: Vec<hardware::Hardware>,
    backend: &mut impl GeometryBackend,
) -> InsertionOrder {
    const BACKTRACK_STATES: usize = 256;
    let n = geom.graph.parts.len();
    // The members, then the hardware ([`hardware`]).
    let bodies = geom.handles.len();
    let unmeasured = hardware
        .iter()
        .zip(&geom.items)
        .find_map(|(h, item)| item.is_none().then(|| unmeasured_detail(h, "springs")));
    let failure = |diagnostic: crate::diag::Diagnostic| InsertionOrder {
        outcome: if diagnostic.severity == crate::diag::Severity::Error {
            OrderOutcome::Blocked
        } else {
            OrderOutcome::Indeterminate
        },
        blocked: (1..n).collect(),
        detail: diagnostic.message.clone(),
        chain_diagnostics: vec![diagnostic],
        ..Default::default()
    };
    if let Some(d) = poses.diagnostics.first() {
        return failure(d.clone());
    }
    let first_site = poses
        .elements
        .first()
        .map(|p| p.site)
        .or_else(|| poses.general.first().map(|p| p.site));
    let Some(first) = first_site.and_then(|id| geom.design.spring_sites.get(id.0)) else {
        return InsertionOrder::default();
    };
    let span = first.span;
    // The usual printed-screw check view supplies the all-angle envelopes.
    // Spring mounting still needs an axial withdrawal through each engaged thread.
    let has_unbounded_motion = geom.graph.edges.iter().any(|e| {
        geom.design.connectors.get(e.connector).is_some_and(|c| {
            matches!(c.kind, ConnectorKind::Ride { .. })
                || (matches!(c.kind, ConnectorKind::Screw { .. }) && !geom.design.check_view)
        })
    });
    if has_unbounded_motion {
        return failure(first.diagnostic(
            geom.design,
            "spring mounting cannot bound a ride or printed screw transition",
            "W0832",
        ));
    }
    let traced_screws = geom.screw_cuts.iter().map(|cut| cut.connector).collect();
    let t_scene = std::time::Instant::now();
    let scene = match crate::spring_mount::Scene::new(
        geom.design,
        geom.graph,
        solved,
        poses,
        &geom.handles[..n],
        (traced_screws, hardware),
        backend,
    ) {
        Ok(scene) => scene,
        Err(d) => return failure(d),
    };
    if !geom.design.printed_leaves.is_empty() {
        for (i, solid) in scene.rigid_members().enumerate() {
            if let (Some(h), Some(b), Some(s)) = (
                geom.handles.get_mut(i),
                geom.boxes.get_mut(i),
                geom.sboxes.get_mut(i),
            ) {
                *h = solid.0;
                *b = solid.1;
                *s = trusted_box(b);
            }
        }
    }
    let mut fixed: Vec<bool> = geom
        .graph
        .parts
        .iter()
        .enumerate()
        .map(|(m, _)| m == 0 || geom.aboard.stands(m) || geom.aboard.goes_along(m))
        .collect();
    if let Some(d) = scene.fixed_seats(&fixed) {
        return failure(d);
    }
    fixed.resize(bodies, false);
    let attached: Vec<Vec<usize>> = (0..bodies).map(|x| geom.aboard.on(x).to_vec()).collect();
    let mut joint_neighbors = vec![vec![]; n];
    for e in &geom.graph.edges {
        if geom.design.connectors[e.connector].kind != ConnectorKind::Attach {
            joint_neighbors[e.a].push(e.b);
            joint_neighbors[e.b].push(e.a);
        }
    }
    let mut screws = vec![Vec::new(); bodies];
    for e in &geom.graph.edges {
        if let Some(spec) = geom
            .design
            .connectors
            .get(e.connector)
            .and_then(|c| c.kind.screw())
            .and_then(|k| geom.design.screws.get(k))
        {
            let connector = &geom.design.connectors[e.connector];
            let disengagement = (|| {
                let hole = geom.design.threads.get(spec.hole)?;
                let thread = geom.design.threads.get(spec.thread)?;
                let a = crate::assembly::world_interface_frame(
                    geom.design,
                    geom.graph,
                    solved,
                    connector.a,
                    e.a,
                )?;
                let b = crate::assembly::world_interface_frame(
                    geom.design,
                    geom.graph,
                    solved,
                    connector.b,
                    e.b,
                )?;
                let relative = a.inverse().compose(&b);
                let [x, y, z] = relative.z_axis();
                (x.abs() <= 1e-9 && y.abs() <= 1e-9 && z >= 1.0 - 1e-9).then(|| {
                    [
                        (relative.trans[2] + thread.length + hole.pitch).max(0.0),
                        (hole.length - relative.trans[2]).max(0.0),
                    ]
                })
            })();
            let screw = SpringScrew {
                hole: e.a,
                thread: e.b,
                turns: spec.turns().hole(),
                disengagement,
            };
            screws[e.a].push(screw);
            screws[e.b].push(SpringScrew {
                turns: spec.turns().thread(),
                ..screw
            });
        }
    }
    if crate::mounting::applies(geom.design) {
        fastener_exits(geom, &screws, &scene);
    }
    let slots = geom.cands.iter().map(Vec::len).max().unwrap_or(0);
    let mut search = SpringSearch {
        geom,
        rigid_pairs: (0..slots).map(|_| PairMemo::new(bodies)).collect(),
        rows: BTreeMap::new(),
        started: std::time::Instant::now(),
        movers: vec![None; bodies],
        names: crate::assembly::member_display_names(geom.design, geom.graph),
        screws,
        attached,
        joint_neighbors,
        scene,
        span,
        fixed,
        parents: crate::assembly::parent_edges(geom.graph),
        // The greedy path can visit one state per member. The extra states
        // bound backtracking regardless of how many candidates each state tries.
        states_left: n.saturating_add(BACKTRACK_STATES),
        exhausted: false,
        failed: BTreeMap::new(),
        deepest_stall: None,
        steps: Vec::new(),
        last_hardware: Vec::new(),
        hardware_past_springs: BTreeMap::new(),
        sub_base: None,
        group_pairs: BTreeMap::new(),
        group_slides: BTreeMap::new(),
        sub_orders: BTreeMap::new(),
        carry_plans: BTreeMap::new(),
        carry_pairs: BTreeMap::new(),
        carry_refusals: BTreeMap::new(),
        carry_blockers: BTreeMap::new(),
        rigid_budget: rigid_path::Budget::full(),
        bench_budget: rigid_path::Budget::full(),
        widen: false,
    };
    // ENVIRONMENT geometry that stands about (the field, a string drawn for one pose) is absent
    // from this search as from the rigid one ([`solve_order_located_on`]), unless a spring bears on
    // it, whose seat must stay where the spring is installed. What is aboard a part is there with it
    // ([`aboard`]).
    let present: Vec<bool> = (0..n)
        .map(|m| !search.geom.aboard.stands(m) || search.scene.is_spring_seat(m))
        .chain(
            geom.hardware()
                .map(|h| geom.item(h).is_some_and(|i| !i.mounted.is_empty())),
        )
        .collect();
    crate::ride_assembly::note("  mounting search: the spring scene", t_scene);
    let t_holds = std::time::Instant::now();
    search.scene.enable_holds(backend, &present);
    crate::ride_assembly::note("  mounting search: the held closing members", t_holds);
    let t_guides = std::time::Instant::now();
    let conflicts = search.guide_conflicts(backend, &present);
    crate::ride_assembly::note("  mounting search: the coil guide conflicts", t_guides);
    match conflicts {
        Err(d) => return failure(d),
        Ok(conflicts) if !conflicts.is_empty() => {
            let mut blocked: Vec<usize> = conflicts.iter().flat_map(|(_, m)| *m).collect();
            blocked.sort_unstable();
            blocked.dedup();
            // One witnessed conflict proves that no order exists; unproven carries alone leave
            // the verdict open.
            let witnessed = conflicts
                .iter()
                .find(|(d, _)| d.severity == crate::diag::Severity::Error);
            let (outcome, lead) = match witnessed {
                Some((d, _)) => (OrderOutcome::Blocked, d),
                None => (OrderOutcome::Indeterminate, &conflicts[0].0),
            };
            return InsertionOrder {
                outcome,
                blocked,
                detail: lead.message.clone(),
                chain_diagnostics: conflicts.into_iter().map(|(d, _)| d).collect(),
                ..Default::default()
            };
        }
        Ok(_) => {}
    }
    let t_search = std::time::Instant::now();
    let mut searched = search.withdraw(backend, present.clone());
    if search.exhausted && !search.carry_blockers.is_empty() {
        // Retry with obstructions learned late in the first traversal. Keep the
        // geometry certificates and the fully explored dead ends.
        search.steps.clear();
        search.exhausted = false;
        search.states_left = n.saturating_add(BACKTRACK_STATES);
        searched = search.withdraw(backend, present.clone());
    }
    if let Err(standard) = searched {
        // Retry only after the existing path families have had their full search.
        // A failed state or bench order may now have additional legal moves.
        let standard_stall = search.deepest_stall.take();
        let exhausted = search.exhausted;
        search.steps.clear();
        search.failed.clear();
        search.sub_orders.clear();
        search.exhausted = false;
        search.states_left = n.saturating_add(BACKTRACK_STATES);
        search.widen = true;
        searched = if search.withdraw(backend, present.clone()).is_ok() {
            Ok(())
        } else {
            search.deepest_stall = standard_stall;
            search.exhausted = exhausted;
            Err(standard)
        };
    }
    crate::ride_assembly::note("  mounting search: the withdrawals", t_search);
    match searched {
        Err(d) => {
            let Some(stall) = search.deepest_stall.take() else {
                return failure(d);
            };
            // A closing member left at the stall that only its carry can mount: the carry's
            // refusal is why ([`SpringSearch::guide_conflicts`]).
            let carry = search
                .carry_refusals
                .iter()
                .find(|(b, _)| stall.remaining.contains(b))
                .map(|(_, (_, d))| d.clone());
            let diagnostic = if let Some(carry) = carry {
                carry
            } else if d.severity == crate::diag::Severity::Warning || search.exhausted {
                match search.geom.hardware().next() {
                    // It names its spring already.
                    Some(_) => crate::diag::Diagnostic {
                        severity: crate::diag::Severity::Warning,
                        ..stall.diagnostic.with_code("W0832")
                    },
                    // (The report of a design without bolts and nuts stays word for word.)
                    None => search.warning(&stall.diagnostic.message),
                }
            } else {
                stall.diagnostic
            };
            let mut result = failure(diagnostic);
            let total = search.fixed.iter().filter(|&&fixed| !fixed).count();
            result.detail = format!(
                "{} of {total} withdrawals verified before the deepest stall: {}",
                stall.depth, result.detail,
            );
            if search.exhausted {
                result
                    .detail
                    .push_str(" (mounting search state budget exhausted)");
            }
            result.blocked = stall.remaining;
            // (What this search does not find proves nothing, but for a bolt no order helps.)
            let stuck = hopeless_bolts(search.geom, backend, &present);
            if !stuck.is_empty() {
                let why: Vec<&str> = stuck.iter().map(|s| s.why.as_str()).collect();
                result.detail = format!("no insertion order: {}", why.join("; "));
                result.outcome = OrderOutcome::Blocked;
                result.chain_diagnostics.clear();
                result.stuck_hardware = stuck;
            }
            result
        }
        Ok(()) => {
            let mut mounted = Mounted {
                withdrawals: vec![None; n],
                withdrawal_pre: vec![None; n],
                order: vec![0],
                ..Default::default()
            };
            let withdrawn = Withdrawn {
                steps: search.steps,
                last_hardware: search.last_hardware,
            };
            mounted.extend(geom, withdrawn, false);
            let Mounted {
                withdrawals,
                withdrawal_pre,
                order,
                fastener_paths,
                rigid_paths,
                mut spring_steps,
                subassemblies,
                carries,
                releases,
                hardware,
            } = mounted;
            crate::spring_mount::mark_holds(&mut spring_steps, &releases, &order);
            let mut detail = order_detail(&order_excluding_ground(&order));
            for g in &subassemblies {
                detail.push_str(&format!(
                    "; parts {} go in pre-assembled",
                    member_list(&g.members)
                ));
            }
            for c in &carries {
                detail.push_str(&format!(
                    "; #{} is carried in on {}",
                    c.closer,
                    member_list(&c.carriers)
                ));
            }
            let mut holds: Vec<(usize, usize)> = spring_steps
                .iter()
                .filter_map(|s| Some((s.closer, s.held_until?)))
                .collect();
            holds.sort_unstable();
            holds.dedup();
            for (closer, until) in holds {
                detail.push_str(&format!("; #{closer} is held until #{until} is in"));
            }
            if let Some(why) = unmeasured {
                return InsertionOrder {
                    outcome: OrderOutcome::Indeterminate,
                    blocked: (1..n).collect(),
                    detail: why,
                    ..Default::default()
                };
            }
            InsertionOrder {
                hardware,
                detail,
                order,
                withdrawals,
                withdrawal_pre,
                fastener_paths,
                rigid_paths,
                spring_steps,
                subassemblies,
                carries,
                joint_ways: geom.joint_ways(&[]),
                ..Default::default()
            }
        }
    }
}

/// The mounting order read back from the spring search's withdrawals ([`StepRec`]).
#[derive(Default)]
struct Mounted {
    withdrawals: Vec<Option<[f64; 3]>>,
    withdrawal_pre: Vec<Option<([f64; 3], f64)>>,
    fastener_paths: BTreeMap<usize, FastenerPath>,
    rigid_paths: BTreeMap<usize, RigidPath>,
    order: Vec<usize>,
    spring_steps: Vec<crate::spring_mount::SpringStep>,
    subassemblies: Vec<Subassembly>,
    carries: Vec<Carry>,
    /// Spring site → the member whose insertion releases its held closing member.
    releases: BTreeMap<usize, usize>,
    hardware: Vec<HardwareStep>,
}

impl Mounted {
    /// Append what was `withdrawn` in mounting order: a group's base, then its own
    /// pre-assembly, recorded as one [`Subassembly`]; a carry's guides after its closer (group).
    /// `bench`: they are a group's own.
    fn extend(&mut self, geom: &LocatedGeom<'_>, withdrawn: Withdrawn, bench: bool) {
        self.fit(geom, withdrawn.last_hardware, bench);
        for rec in withdrawn.steps.into_iter().rev() {
            let m = rec.member;
            self.fit(geom, rec.loose, bench);
            if rec.candidate.axis != [0.0; 3] {
                self.withdrawals[m] = Some(rec.candidate.axis);
            }
            self.withdrawal_pre[m] = rec.candidate.pre;
            if let Some(path) = rec.fastener_path {
                self.fastener_paths.insert(m, path);
            }
            if let Some(path) = rec.rigid_path {
                self.rigid_paths.insert(m, path);
            }
            self.spring_steps.extend(rec.springs);
            let start = self.order.len();
            self.order.push(m);
            if let Some(inner) = rec.group {
                let at = self.subassemblies.len();
                self.extend(geom, inner, true);
                self.subassemblies.insert(
                    at,
                    Subassembly {
                        members: self.order[start..].to_vec(),
                        axis: rec.candidate.axis,
                    },
                );
            }
            // A carry's guides follow its closing member (or the closer's whole group), each
            // CARRIER GROUP as one unit: its base, then its own pre-assembly (recorded as one
            // [`Subassembly`], like the closer's group).
            if let Some(mut carry) = rec.carry {
                for (base, inner) in rec.carriers {
                    let start = self.order.len();
                    self.withdrawals[base] = Some(rec.candidate.axis);
                    self.order.push(base);
                    if let Some(inner) = inner {
                        let at = self.subassemblies.len();
                        self.extend(geom, inner, true);
                        self.subassemblies.insert(
                            at,
                            Subassembly {
                                members: self.order[start..].to_vec(),
                                axis: rec.candidate.axis,
                            },
                        );
                    }
                    carry.carrier_groups.push(self.order[start..].to_vec());
                }
                self.carries.push(carry);
            }
            // The part whose insertion releases a hold: a group's last member, once the
            // whole pre-assembled group is in (not its base on the bench).
            let last = self.order.last().copied().unwrap_or(m);
            for site in &rec.releases {
                self.releases.insert(*site, last);
            }
            self.fit(geom, rec.hardware, bench);
        }
    }

    /// Append the hardware taken out along `ways` ([`StepRec::hardware`]), the last one first.
    fn fit(&mut self, geom: &LocatedGeom<'_>, ways: Vec<(usize, usize)>, bench: bool) {
        for (h, k) in ways.into_iter().rev() {
            let (Some(item), c) = (geom.item(h), geom.cands[h][k]) else {
                continue;
            };
            self.hardware.push(HardwareStep {
                connector: item.connector,
                kind: item.kind,
                members: item.members,
                after: self.order.len(),
                bench,
                displaced: 0,
                legs: c.pre.into_iter().chain([(c.axis, c.retraction)]).collect(),
                engaged: item.engaged,
                path: None,
            });
        }
    }
}

#[derive(Clone, Copy)]
struct SpringScrew {
    hole: usize,
    thread: usize,
    turns: bool,
    disengagement: Option<[f64; 2]>,
}

/// How far (mm) past its thread's disengagement a printed-screw member travels along its
/// axis before a [`fastener_exits`] bend.
const FASTENER_EXIT_CLEARANCE_MM: f64 = 1.0;

/// FASTENER EXITS of the spring-mounting search: a member engaged in exactly one printed
/// screw it turns in (a nut on a long stud, a screw under an overhang) may unscrew along the
/// thread axis only until its thread is out of engagement (the measured disengagement + a
/// clearance) and then leave sideways — along every world axis across the thread axis, then
/// the horizontal diagonals — instead of first travelling its whole own extent. Appended
/// after its other candidates (an L-shaped withdrawal like those: its first leg is swept
/// with the thread zone exempt, its second leg between both whole bodies —
/// [`LocatedGeom::corner_bodies`] — so material still in the hole after the thread is out
/// cannot leave sideways through the hole's teeth).
fn fastener_exits(
    geom: &mut LocatedGeom<'_>,
    screws: &[Vec<SpringScrew>],
    scene: &crate::spring_mount::Scene<'_>,
) {
    for m in 1..geom.cands.len() {
        let [s] = screws[m].as_slice() else {
            continue;
        };
        if !geom.both_ways[m] || scene.is_spring_seat(m) || !s.turns {
            continue;
        }
        let Some(cut) = geom
            .screw_cuts
            .iter()
            .find(|c| c.hole == s.hole && c.screw == s.thread)
        else {
            continue;
        };
        let Some([out, _]) = s.disengagement else {
            continue;
        };
        let leg = out + FASTENER_EXIT_CLEARANCE_MM;
        // Out of the hole: the thread member against the hole's +Z, the hole member along it.
        let first = if m == s.thread {
            cut.axis.map(|x| -x)
        } else {
            cut.axis
        };
        if !(leg.is_finite() && leg > 0.0 && first.iter().all(|x| x.is_finite())) {
            continue;
        }
        let corner = shifted_box(&geom.boxes[m], first, leg);
        let mut added = Vec::new();
        for w in WORLD.into_iter().chain(DIAGONALS) {
            let dot = w[0] * first[0] + w[1] * first[1] + w[2] * first[2];
            if dot.abs() > 0.99 {
                continue;
            }
            let pre = Some((first, leg));
            let known = geom.cands[m].iter().any(|c| {
                c.pre.is_some_and(|(a, l)| {
                    (l - leg).abs() <= 1e-9
                        && a.iter().zip(first).all(|(p, q)| (p - q).abs() <= 1e-9)
                }) && c.axis.iter().zip(w).all(|(p, q)| (p - q).abs() <= 1e-9)
            });
            if !known {
                added.push(Candidate {
                    axis: w,
                    retraction: retraction_along(&geom.boxes, &corner, w),
                    pre,
                });
            }
        }
        geom.cands[m].extend(added);
    }
}

/// The connector kinds that FASTEN two parts into one carried unit (a subassembly of the
/// spring-mounting search, [`SpringSearch::withdraw_groups`]): held in every direction but a
/// dovetail's own slide, which the other fastenings of a joined pair or the unit's motion
/// decide.
fn binds(kind: ConnectorKind) -> bool {
    matches!(
        kind,
        ConnectorKind::Screw { .. }
            | ConnectorKind::Glued
            | ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::PanelMount
            | ConnectorKind::Dovetail { .. }
            | ConnectorKind::Peg { .. }
            | ConnectorKind::Lock { .. }
            | ConnectorKind::Bayonet { .. }
    )
}

/// The base of a subassembly: its member with the largest box (the lowest index of equal
/// ones) — fixed while the group is put together on its own.
fn group_base(geom: &LocatedGeom<'_>, group: &[usize]) -> usize {
    let volume = |m: usize| {
        let b = &geom.boxes[m];
        (0..3)
            .map(|k| (b.max[k] - b.min[k]).max(0.0))
            .product::<f64>()
    };
    let mut best = group[0];
    for &m in &group[1..] {
        if volume(m) > volume(best) {
            best = m;
        }
    }
    best
}

/// The straight axes a subassembly may leave along: its members' straight candidate axes
/// (in member order, deduplicated), then the world axes.
fn group_axes(geom: &LocatedGeom<'_>, group: &[usize]) -> Vec<[f64; 3]> {
    let mut axes: Vec<[f64; 3]> = Vec::new();
    let own = group.iter().flat_map(|&m| {
        geom.cands[m]
            .iter()
            .filter(|c| c.pre.is_none())
            .map(|c| c.axis)
    });
    for a in own.chain(WORLD) {
        let dup = axes
            .iter()
            .any(|x| x[0] * a[0] + x[1] * a[1] + x[2] * a[2] > 1.0 - 1e-9);
        if !dup && a.iter().all(|x| x.is_finite()) {
            axes.push(a);
        }
    }
    axes
}

/// One rigid sweep of a carry ([`SpringSearch::withdraw_carry`]).
struct CarrySweep {
    /// The member swept.
    member: usize,
    /// How far it moves along the carry's axis (mm).
    travel: f64,
    /// The present parts it is swept against.
    against: Vec<bool>,
    /// What the sweep is, for the message.
    what: &'static str,
    /// The other members of its carrier group, for the message (empty for a member that
    /// moves on its own).
    with: Vec<usize>,
}

/// The union of the boxes of `members` — the extent of a unit that moves as one (a carrier
/// group), for its retraction ([`retraction_along`]). Empty members: an empty box.
fn box_union(boxes: &[BBox], members: &[usize]) -> BBox {
    let mut union = BBox {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    };
    for b in members.iter().filter_map(|&m| boxes.get(m)) {
        for k in 0..3 {
            union.min[k] = union.min[k].min(b.min[k]);
            union.max[k] = union.max[k].max(b.max[k]);
        }
    }
    union
}

/// How far a part with box `b` withdraws along unit `axis` to clear every box in `boxes`
/// (the whole assembly's extent along it) plus the margin — the straight candidates' rule.
fn retraction_along(boxes: &[BBox], b: &BBox, axis: [f64; 3]) -> f64 {
    let project = |b: &BBox| -> (f64, f64) {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &x in &[b.min[0], b.max[0]] {
            for &y in &[b.min[1], b.max[1]] {
                for &z in &[b.min[2], b.max[2]] {
                    let p = x * axis[0] + y * axis[1] + z * axis[2];
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
        }
        (lo, hi)
    };
    let (lo, _) = project(b);
    let far = boxes
        .iter()
        .map(|b| project(b).1)
        .fold(f64::NEG_INFINITY, f64::max);
    (far - lo).max(0.0) + RETRACTION_MARGIN_MM
}

/// All that a search of the spring mounting took out ([`SpringSearch::withdraw`]), in
/// disassembly order.
#[derive(Clone)]
struct Withdrawn {
    steps: Vec<StepRec>,
    /// The hardware that was still in when every part was out, last: it holds what stays (the
    /// ground, a group's base) to nothing that is mounted.
    last_hardware: Vec<(usize, usize)>,
}

/// One withdrawal of the spring-mounting search (in disassembly order).
#[derive(Clone)]
struct StepRec {
    /// The member withdrawn (a group's: its base).
    member: usize,
    /// Its certified withdrawal (a group's: the direction the whole group left along).
    candidate: Candidate,
    fastener_path: Option<FastenerPath>,
    rigid_path: Option<RigidPath>,
    /// The hardware that left before it, in that order: `(item, its candidate way)`.
    hardware: Vec<(usize, usize)>,
    /// The panel nuts that lay loose once it was out, and followed it.
    loose: Vec<(usize, usize)>,
    /// The spring actions it caused.
    springs: Vec<crate::spring_mount::SpringStep>,
    /// The spring sites whose held closing member this withdrawal begins to hold (in the
    /// mounting order: its insertion releases them).
    releases: Vec<usize>,
    /// A subassembly withdrawn as one unit: its members' own pre-assembly withdrawals.
    group: Option<Withdrawn>,
    /// A CARRY's CARRIER GROUPS, in the order they go in: each group's base and, for a group
    /// that is [`SpringSearch::pre_assembled`], its own withdrawals (as [`Self::group`]). Empty
    /// unless [`Self::carry`] is set.
    carriers: Vec<(usize, Option<Withdrawn>)>,
    /// A CARRY ([`SpringSearch::withdraw_carry`]): `member` (the closing member) brought
    /// home by its guides.
    carry: Option<Carry>,
}

struct FastenerLead {
    body: Handle,
    bounds: BBox,
    obstacles: Vec<rigid_path::Solid>,
    springs: Vec<BBox>,
    outward: [f64; 3],
    pivot: [f64; 3],
    lead: f64,
}

/// What [`SpringSearch::withdraw`] tries in one state, in order.
enum Trial {
    /// A member's straight (`false`) or L-shaped (`true`) withdrawals.
    Single(usize, bool),
    /// The same with the hardware in its way taken out first (put in after it).
    PastHardware(usize, bool),
    /// A screw that changes orientation once it has disengaged.
    TiltFastener(usize),
    /// Wider searches after the cheaper moves have stalled.
    RigidPaths,
    /// The subassemblies ([`SpringSearch::withdraw_groups`]) whose withdrawal begins a
    /// hold (`true`) or not.
    Groups(bool),
    /// The carries ([`SpringSearch::withdraw_carry`]), after everything else.
    Carry,
}

struct SpringStall {
    depth: usize,
    remaining: Vec<usize>,
    diagnostic: crate::diag::Diagnostic,
}

struct SpringSearch<'a> {
    geom: &'a LocatedGeom<'a>,
    /// Per candidate slot, every `(member, other)` pair verdict judged so far.
    rigid_pairs: Vec<PairMemo>,
    /// Per `(candidate slot, member)`, the row's failing judgements ([`Self::obstacle`]).
    rows: BTreeMap<(usize, usize), RowHistory>,
    movers: Vec<Option<Mover>>,
    names: Vec<String>,
    screws: Vec<Vec<SpringScrew>>,
    attached: Vec<Vec<usize>>,
    joint_neighbors: Vec<Vec<usize>>,
    scene: crate::spring_mount::Scene<'a>,
    span: crate::span::Span,
    fixed: Vec<bool>,
    parents: Vec<Option<usize>>,
    /// When the search started (profiling only — never read by a decision).
    started: std::time::Instant,
    states_left: usize,
    exhausted: bool,
    /// The states known to fail, by their present set and — inside a subassembly's own
    /// search — the group's base (fixed there).
    failed: BTreeMap<(Vec<bool>, Option<usize>), crate::diag::Diagnostic>,
    deepest_stall: Option<SpringStall>,
    steps: Vec<StepRec>,
    /// [`Withdrawn::last_hardware`] of the search that has just come to its end.
    last_hardware: Vec<(usize, usize)>,
    /// Whether an item passes the springs that stand on its way in
    /// ([`crate::spring_mount::Scene::hardware_way_in`]), by the item and those springs.
    hardware_past_springs: BTreeMap<(usize, Vec<usize>), Result<(), crate::diag::Diagnostic>>,
    /// Inside a subassembly's own search: its base (held fixed).
    sub_base: Option<usize>,
    /// The group withdrawals' pair verdicts, by axis bits ([`Self::withdraw_groups`]).
    group_pairs: BTreeMap<[u64; 3], PairMemo>,
    /// The group withdrawals' continuous certificates ([`continuous_slide_status`]) by
    /// `(member, other, axis bits, travel bits)` ([`Self::withdraw_groups`]).
    group_slides: BTreeMap<(usize, usize, [u64; 3], u64), Status>,
    /// Each subassembly's own mounting order once searched ([`Self::subassembly`]).
    sub_orders: BTreeMap<Vec<bool>, Option<Withdrawn>>,
    /// The CARRIES open to closing members ([`Self::guide_conflicts`]), by closing member.
    carry_plans: BTreeMap<usize, crate::spring_mount::CarryPlan>,
    /// The carries' sampled pair verdicts, by axis and travel bits
    /// ([`Self::translation_clear`]).
    carry_pairs: BTreeMap<([u64; 3], u64), PairMemo>,
    /// One reason per closing member when its carry is unproven. Prefer states with more
    /// of the guides' resting riders grouped with them, then deeper states.
    carry_refusals: BTreeMap<usize, ((usize, usize), crate::diag::Diagnostic)>,
    /// Parts witnessed obstructing a carry, by closing member. These only order trials.
    carry_blockers: BTreeMap<usize, BTreeSet<usize>>,
    rigid_budget: rigid_path::Budget,
    /// The work limit of every bench assembly together ([`Self::subassembly`]), so that
    /// what was spent on the machine cannot keep a group from being put together.
    bench_budget: rigid_path::Budget,
    widen: bool,
}

impl SpringSearch<'_> {
    fn withdraw(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: Vec<bool>,
    ) -> Result<(), crate::diag::Diagnostic> {
        if let Some(d) = self.failed.get(&(present.clone(), self.sub_base)) {
            return Err(d.clone());
        }
        let mut members: Vec<_> = (1..self.parents.len())
            .filter(|&m| present[m] && !self.fixed[m])
            .collect();
        if members.is_empty() {
            return self.withdraw_last_hardware(backend, present);
        }
        let Some(next) = self.states_left.checked_sub(1) else {
            self.exhausted = true;
            return Err(self.warning("the bounded mounting search exhausted its state budget"));
        };
        self.states_left = next;
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]     mounting search: state with {} members left, depth {}, {} states left, {:.1} s",
                members.len(),
                self.steps.len(),
                next,
                self.started.elapsed().as_secs_f64()
            );
        }
        let mut has_dependents = vec![false; present.len()];
        for &child in &members {
            for member in parent_touch(self.geom.graph, &self.parents, child)
                .into_iter()
                .flatten()
            {
                has_dependents[member] = true;
            }
        }
        // A held closing member ([`crate::spring_mount`]'s holds) is tried first: taking it
        // out ends its hold in this reverse search, so in the mounting order the hold spans
        // as few steps as the geometry allows.
        let held = self.scene.held(&present);
        members.sort_by_key(|&m| {
            let last = (!self.geom.bought(m), has_dependents[m]);
            (!held.contains(&m), last)
        });
        // A withdrawal that BEGINS a hold (in the mounting order: the part that releases a
        // held closing member) is tried after every other one, for the same reason.
        let begins: Vec<bool> = (0..present.len())
            .map(|m| {
                present[m] && !self.fixed[m] && {
                    let mut after = present.clone();
                    after[m] = false;
                    for &r in &self.attached[m] {
                        after[r] = false;
                    }
                    self.scene.begins_hold(&present, &after)
                }
            })
            .collect();
        let mut blocked = None;
        let mut unresolved = None;
        let mut traced_collision = None;
        let mut collision = None;
        let mut screw_wait = None;
        let mut guide_wait = None;
        let mut descended = false;
        let mut tried_removal = vec![false; present.len()];
        let mut tried_groups = Vec::new();
        // An obstructed screw can have dozens of bent exits. Try every
        // member's straight withdrawal before paying for those two-leg sweeps.
        // Then the pre-assembled subassemblies ([`Self::withdraw_groups`]); the
        // withdrawals that begin a hold come last.
        // Try the carry before dismantling a carrier group. Otherwise the reverse search
        // eagerly removes the screws that make the guide and its plate one movable unit.
        // Singles are still tried if the carry fails in this state.
        let carrier_member = self.carrier_priority(&present);
        let mut trials = Vec::new();
        let mut priority = self.carry_blocker_priority(&present);
        let held_carry = self.carry_plans.keys().any(|b| held.contains(b));
        if held_carry {
            trials.push(Trial::Carry);
        }
        for &m in &members {
            priority[m] &= !carrier_member[m] && !begins[m];
            if priority[m] {
                trials.extend([Trial::Single(m, false), Trial::Single(m, true)]);
                if !self.screws[m].is_empty() {
                    trials.push(Trial::TiltFastener(m));
                }
            }
        }
        for deferred in [false, true] {
            if deferred && !held_carry {
                trials.push(Trial::Carry);
            }
            for hold in [false, true] {
                for bent in [false, true] {
                    for &m in &members {
                        if !priority[m] && carrier_member[m] == deferred && begins[m] == hold {
                            trials.push(Trial::Single(m, bent));
                        }
                    }
                }
                for &m in &members {
                    if !priority[m]
                        && carrier_member[m] == deferred
                        && begins[m] == hold
                        && !self.screws[m].is_empty()
                    {
                        trials.push(Trial::TiltFastener(m));
                    }
                }
                if !deferred {
                    trials.push(Trial::Groups(hold));
                }
            }
        }
        if self.geom.hardware().any(|h| present[h]) {
            for bent in [false, true] {
                trials.extend(members.iter().map(|&m| Trial::PastHardware(m, bent)));
            }
        }
        if self.widen {
            trials.push(Trial::RigidPaths);
        }
        for trial in trials {
            let (m, bent, past_hardware) = match trial {
                Trial::Single(m, bent) => (m, bent, false),
                Trial::PastHardware(m, bent) => (m, bent, true),
                Trial::RigidPaths => {
                    if self.withdraw_rigid_paths(
                        backend,
                        &present,
                        &members,
                        &tried_removal,
                        &tried_groups,
                    )? {
                        return Ok(());
                    }
                    continue;
                }
                Trial::TiltFastener(m) => {
                    if tried_removal[m] {
                        continue;
                    }
                    let mark = backend.arena_mark();
                    let path = self.tilt_fastener(backend, &present, m);
                    if let Err(e) = backend.arena_truncate(mark) {
                        return Err(self.warning(&e.message));
                    }
                    let Some((candidate, path)) = path else {
                        continue;
                    };
                    let mut remaining = present.clone();
                    remaining[m] = false;
                    let releases = match self.scene.hold_transition(&present, &remaining) {
                        Ok(releases) => releases,
                        Err(d) => {
                            unresolved.get_or_insert(d);
                            continue;
                        }
                    };
                    tried_removal[m] = true;
                    descended = true;
                    self.steps.push(StepRec {
                        member: m,
                        candidate,
                        fastener_path: Some(path),
                        rigid_path: None,
                        hardware: Vec::new(),
                        loose: Vec::new(),
                        springs: Vec::new(),
                        releases,
                        group: None,
                        carriers: Vec::new(),
                        carry: None,
                    });
                    let result = self.withdraw(backend, remaining);
                    if result.is_ok() || self.exhausted {
                        return result;
                    }
                    self.steps.pop();
                    if let Err(d) = result {
                        unresolved.get_or_insert(d);
                    }
                    continue;
                }
                Trial::Carry => {
                    let mut errors = Vec::new();
                    let mut refused = None;
                    if self.withdraw_carry(backend, &present, &mut errors, &mut refused)? {
                        return Ok(());
                    }
                    if !errors.is_empty() {
                        descended = true;
                    }
                    for d in errors {
                        if d.severity == crate::diag::Severity::Error {
                            blocked.get_or_insert(d);
                        } else {
                            unresolved.get_or_insert(d);
                        }
                    }
                    // A carry open here that its sweeps refuse says more than the single
                    // withdrawals it stands in for.
                    if let Some(d) = refused {
                        unresolved = Some(d);
                    }
                    continue;
                }
                Trial::Groups(hold) => {
                    let mut errors = Vec::new();
                    match self.withdraw_groups(
                        backend,
                        &present,
                        hold,
                        &mut tried_groups,
                        &mut errors,
                    ) {
                        Ok(true) => return Ok(()),
                        Ok(false) => {}
                        Err(d) => return Err(d),
                    }
                    if !errors.is_empty() {
                        descended = true;
                    }
                    for d in errors {
                        if d.severity == crate::diag::Severity::Error {
                            blocked.get_or_insert(d);
                        } else {
                            unresolved.get_or_insert(d);
                        }
                    }
                    continue;
                }
            };
            if tried_removal[m] {
                continue;
            }
            // The third-part guide of a printed coil that stays installed: without it the
            // coil's closing member can never leave (its straight closing path needs the guide
            // fastened to the first seat, its carry needs the guide, the first seat cannot leave
            // before it), so every state past this withdrawal is a dead end — not searched.
            if let Some(site) = self.scene.installed_coil_guided_by(&present, m) {
                tried_removal[m] = true;
                guide_wait.get_or_insert_with(|| {
                    self.warning(&format!(
                        "{} guides printed coil spring #{site}, which stays installed: it cannot \
                         leave before the coil's closing member",
                        self.member(m)
                    ))
                });
                continue;
            }
            let Some(candidates) = self.geom.cands.get(m) else {
                continue;
            };
            // The hardware that holds it to what stays comes out first.
            let (own_hardware, fitted) = match self.unfasten(backend, &present, m) {
                Ok(out) => out,
                Err((d, spring)) => {
                    let slot = if spring {
                        &mut unresolved
                    } else {
                        &mut collision
                    };
                    slot.get_or_insert(d);
                    continue;
                }
            };
            let references = self.attached[m].clone();
            let mut without_references = fitted.clone();
            for &r in &references {
                without_references[r] = false;
            }
            let statics = &without_references;
            if references.iter().any(|&r| {
                self.joint_neighbors[r]
                    .iter()
                    .any(|&o| o != m && statics[o])
            }) {
                unresolved.get_or_insert_with(|| {
                    self.warning("an attached reference is still mated to another part")
                });
                continue;
            }
            for (k, candidate) in candidates.iter().enumerate() {
                if candidate.pre.is_some() != bent {
                    continue;
                }
                let (entry_axis, entry_travel) = candidate
                    .pre
                    .unwrap_or((candidate.axis, candidate.retraction));
                if candidate.pre.is_some() && self.scene.is_spring_seat(m) {
                    continue;
                }
                if !matches!(self.geom.motions.get(m), Some(JointMotion::Straight))
                    || self.geom.extra.get(m).is_some_and(|extra| {
                        extra.unbuilt
                            || extra.carved_self.is_some()
                            || !extra.partners.is_empty()
                            || !extra.press.is_empty()
                            || !extra.locked_by.is_empty()
                    })
                {
                    unresolved.get_or_insert_with(|| {
                        self.warning("a keyed or elastic snap transition could not be bounded")
                    });
                    continue;
                }
                let mut screw_part = None;
                let mut screws = self.screws[m]
                    .iter()
                    .filter(|s| present[s.hole] && present[s.thread]);
                if let Some(&SpringScrew {
                    hole,
                    thread,
                    turns,
                    disengagement,
                }) = screws.next()
                {
                    let along = self
                        .geom
                        .screw_cuts
                        .iter()
                        .find(|c| c.hole == hole && c.screw == thread);
                    let relative = entry_axis.map(|d| if m == thread { d } else { -d });
                    let other = if m == thread { hole } else { thread };
                    if !turns {
                        screw_wait.get_or_insert_with(|| {
                            self.warning(&format!(
                                "{} cannot withdraw until its printed screw mate {} turns free",
                                self.member(m),
                                self.member(other),
                            ))
                        });
                        continue;
                    }
                    let trace = if !references.is_empty() {
                        Some("has attached reference geometry that would turn with it")
                    } else if screws.next().is_some() {
                        Some("is still engaged with multiple printed screw mates")
                    } else if self.scene.is_spring_seat(m) {
                        Some("would turn a spring seat")
                    } else if along.is_none() {
                        Some("has no measured thread-zone allowance")
                    } else {
                        None
                    };
                    if let Some(reason) = trace {
                        unresolved.get_or_insert_with(|| {
                            self.warning(&format!(
                                "printed screw connection between {} and {}: {} {reason}",
                                self.member(hole),
                                self.member(thread),
                                self.member(m),
                            ))
                        });
                        continue;
                    }
                    let Some(cut) = along else {
                        continue;
                    };
                    let axial = cut
                        .axis
                        .into_iter()
                        .zip(relative)
                        .map(|(a, b)| a * b)
                        .sum::<f64>();
                    let direction = if axial < -1.0 + 1e-9 {
                        0
                    } else if axial > 1.0 - 1e-9 && cut.deeper.is_some() {
                        1
                    } else {
                        screw_wait.get_or_insert_with(|| {
                            self.warning(&format!(
                                "{} must withdraw axially from its printed screw mate {}",
                                self.member(m),
                                self.member(other),
                            ))
                        });
                        continue;
                    };
                    if candidate.pre.is_some()
                        && !disengagement.is_some_and(|d| entry_travel >= d[direction] + 1e-6)
                    {
                        screw_wait.get_or_insert_with(|| {
                            self.warning(&format!(
                                "{} cannot clear its printed thread in {} before the bend",
                                self.member(m),
                                self.member(other),
                            ))
                        });
                        continue;
                    }
                    screw_part = Some(if m == thread { hole } else { thread });
                }
                let mut statics = without_references.clone();
                let mut fitted = fitted.clone();
                let mut hardware = own_hardware.clone();
                if past_hardware {
                    let Some(more) = self.hardware_out_of(backend, &fitted, m, k)? else {
                        continue;
                    };
                    for &(h, _) in &more {
                        statics[h] = false;
                        fitted[h] = false;
                    }
                    hardware.extend(more);
                }
                let mv = *self.movers[m].get_or_insert_with(|| self.geom.mover(backend, m));
                let seed = if mv.taint {
                    Status::Indeterminate
                } else {
                    Status::Pass
                };
                // The member's row and its references' rows of slot `k`, judged by
                // [`LocatedGeom::row_verdict`]: the verdicts are the reference scan's
                // ([`member_from_pairs`]) — a pair's verdict never depends on who else is
                // present — and the scan's memo, which names the obstacle, is replayed from
                // the calls only when an obstacle is reported ([`Self::obstacle`]).
                let geom = self.geom;
                let mark = backend.arena_mark();
                let row =
                    geom.row_verdict(backend, &mut self.rigid_pairs[k], m, &statics, seed, &|o| {
                        geom.mover_specs(&mv, m, k, o, &self.screws[m])
                    });
                if row == Status::Fail {
                    self.rows
                        .entry((k, m))
                        .or_default()
                        .calls
                        .push(bits_of(&statics));
                }
                let mut rigid = row;
                statics[m] = false;
                for &r in &references {
                    if rigid == Status::Fail {
                        break;
                    }
                    let along = geom.mover_along(backend, r, m);
                    rigid = worst(
                        rigid,
                        geom.row_verdict(
                            backend,
                            &mut self.rigid_pairs[k],
                            r,
                            &statics,
                            Status::Pass,
                            &|o| geom.specs_along(&along, r, (m, k), o),
                        ),
                    );
                }
                statics[m] = true;
                if let Err(e) = backend.arena_truncate(mark) {
                    return Err(self.warning(&e.message));
                }
                if rigid != Status::Pass
                    && (candidate.pre.is_some()
                        || !references.is_empty()
                        || !self.scene.torsion_hub(&present, m))
                {
                    // The obstacle named is the reference's: the first present member whose
                    // pair the scan's memo holds at `rigid` — asked only when a message
                    // takes it (the first of its kind in this state).
                    if rigid == Status::Indeterminate {
                        if unresolved.is_none() {
                            let obstacle = self.obstacle(backend, (k, m), &statics, rigid, row)?;
                            let mut message =
                                format!("the approach of {} could not be measured", self.member(m));
                            if let Some(o) = obstacle {
                                message.push_str(&format!(" against {}", self.member(o)));
                            }
                            unresolved = Some(self.warning(&message));
                        }
                    } else if let Some(other) = screw_part {
                        if traced_collision.is_none() {
                            let obstacle = self.obstacle(backend, (k, m), &statics, rigid, row)?;
                            let mut message = format!(
                                "thread clearance for {} in {} is traced, but its withdrawal collides",
                                self.member(m), self.member(other),
                            );
                            if let Some(o) = obstacle {
                                message.push_str(&format!(" with {}", self.member(o)));
                            }
                            traced_collision = Some(self.warning(&message));
                        }
                    } else if collision.is_none() {
                        if let Some(o) = self.obstacle(backend, (k, m), &statics, rigid, row)? {
                            collision = Some(self.warning(&format!(
                                "the withdrawal of {} collides with {}",
                                self.member(m),
                                self.member(o)
                            )));
                        }
                    }
                    continue;
                }
                if self.sub_base.is_some() {
                    let mark = backend.arena_mark();
                    let clear = self.clears_bench_hardware(backend, m, candidate, &fitted);
                    if let Err(e) = backend.arena_truncate(mark) {
                        return Err(self.warning(&e.message));
                    }
                    if !clear {
                        if unresolved.is_none() {
                            unresolved = Some(self.warning(&format!(
                                "the approach of {} is not certified clear of the bolts and nuts \
                                 already in its group",
                                self.member(m)
                            )));
                        }
                        continue;
                    }
                }
                let mark = backend.arena_mark();
                let result = (|| {
                    let step = self.scene.transition(
                        backend,
                        &statics,
                        m,
                        entry_axis,
                        entry_travel,
                        rigid == Status::Pass,
                    )?;
                    if (!references.is_empty() || candidate.pre.is_some()) && !step.is_empty() {
                        return Err(self.warning(
                            "a spring closure needs a straight approach by the closing member",
                        ));
                    }
                    if let Some(pre) = candidate.pre {
                        self.scene.check_departure(
                            backend,
                            &statics,
                            m,
                            pre,
                            candidate.axis,
                            candidate.retraction,
                        )?;
                    }
                    for &r in &references {
                        let step = self.scene.transition(
                            backend,
                            &fitted,
                            r,
                            entry_axis,
                            entry_travel,
                            true,
                        )?;
                        if !step.is_empty() {
                            return Err(self.warning(
                                "an attached reference changes the spring's mounting state",
                            ));
                        }
                        if let Some(pre) = candidate.pre {
                            self.scene.check_departure(
                                backend,
                                &fitted,
                                r,
                                pre,
                                candidate.axis,
                                candidate.retraction,
                            )?;
                        }
                    }
                    Ok(step)
                })();
                if let Err(e) = backend.arena_truncate(mark) {
                    return Err(self.warning(&e.message));
                }
                let mut remaining = fitted.clone();
                remaining[m] = false;
                for &r in &references {
                    remaining[r] = false;
                }
                let loose = self.follow_loose_nuts(backend, &mut remaining)?;
                // The remainder decides the holds: one try per member, like a descent.
                let result = result.and_then(|step| {
                    let releases = self.scene.hold_transition(&present, &remaining);
                    if releases.is_err() {
                        tried_removal[m] = true;
                    }
                    Ok((step, releases?))
                });
                let result = match result {
                    Ok((step, releases)) => {
                        descended = true;
                        tried_removal[m] = true;
                        self.steps.push(StepRec {
                            member: m,
                            candidate: *candidate,
                            fastener_path: None,
                            rigid_path: None,
                            hardware,
                            loose,
                            springs: step,
                            releases,
                            group: None,
                            carriers: Vec::new(),
                            carry: None,
                        });
                        let result = self.withdraw(backend, remaining);
                        if result.is_ok() || self.exhausted {
                            return result;
                        }
                        self.steps.pop();
                        result
                    }
                    Err(d) => Err(d),
                };
                if let Err(d) = result {
                    if d.severity == crate::diag::Severity::Error {
                        blocked.get_or_insert(d);
                    } else {
                        unresolved.get_or_insert(d);
                    }
                }
                // A certified withdrawal leaves the same seated remainder
                // for this member regardless of which path took it there.
                if tried_removal[m] {
                    break;
                }
            }
        }
        let d = unresolved
            .or(blocked)
            .or(traced_collision)
            .or(collision)
            .or(screw_wait)
            .or(guide_wait)
            .unwrap_or_else(|| {
                self.warning("no rigid withdrawal was available for the spring installation")
            });
        if !descended
            && self
                .deepest_stall
                .as_ref()
                .is_none_or(|best| self.steps.len() > best.depth)
        {
            self.deepest_stall = Some(SpringStall {
                depth: self.steps.len(),
                remaining: members,
                diagnostic: d.clone(),
            });
        }
        self.failed.insert((present, self.sub_base), d.clone());
        Err(d)
    }

    /// Whether `m` leaves its group on the bench past the bolts, washers and nuts that
    /// fasten the others to each other: certified continuously along each leg.
    fn clears_bench_hardware(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        way: &Candidate,
        present: &[bool],
    ) -> bool {
        let mut others = present.to_vec();
        others[m] = false;
        for &r in &self.attached[m] {
            others[r] = false;
        }
        let Some(hardware) = self.scene.carried_hardware(&others) else {
            return false;
        };
        if hardware.is_empty() {
            return true;
        }
        let clear = |x: &usize| self.clears_solids(backend, *x, way, &hardware);
        self.geom.with_load(&[m]).iter().all(clear)
    }

    /// Whether body `x` moves along `way` past the solids `hardware`, certified continuously along
    /// each leg.
    fn clears_solids(
        &self,
        backend: &mut impl GeometryBackend,
        x: usize,
        way: &Candidate,
        hardware: &[(Handle, BBox)],
    ) -> bool {
        let Some(mut bounds) = self.geom.sboxes[x] else {
            return false;
        };
        let mut body = self.geom.handles[x];
        let legs = way
            .pre
            .into_iter()
            .chain(std::iter::once((way.axis, way.retraction)));
        for (axis, travel) in legs {
            if !hardware.iter().all(|(other, other_bounds)| {
                continuous_slide_status(
                    backend,
                    body,
                    &bounds,
                    *other,
                    other_bounds,
                    axis,
                    travel,
                    PRESS_FIT_ALLOWANCE,
                    false,
                ) == Status::Pass
            }) {
                return false;
            }
            let Ok(moved) = translate_sample(backend, body, axis, travel) else {
                return false;
            };
            body = moved;
            for k in 0..3 {
                bounds.min[k] += axis[k] * travel;
                bounds.max[k] += axis[k] * travel;
            }
        }
        true
    }

    fn withdraw_rigid_paths(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        members: &[usize],
        tried: &[bool],
        tried_groups: &[Vec<usize>],
    ) -> Result<bool, crate::diag::Diagnostic> {
        if self.rigid_budget.spent() {
            return Ok(false);
        }
        let candidates: Vec<_> = members
            .iter()
            .copied()
            .filter(|&m| !tried[m])
            .map(|m| vec![m])
            .chain(
                advanced::components(self.geom, present)
                    .into_iter()
                    .filter(|g| {
                        self.sub_base.is_none()
                            && g.len() > 1
                            && !g.iter().any(|&m| self.fixed[m])
                            && !tried_groups.contains(g)
                    }),
            )
            .filter(|g| {
                g.iter().all(|&m| {
                    !self.scene.is_spring_seat(m)
                        && self.scene.installed_coil_guided_by(present, m).is_none()
                })
            })
            .collect();
        let mut groups = Vec::new();
        for group in candidates {
            let Some((first, fitted)) = self.loosen(backend, &group, present) else {
                continue;
            };
            if advanced::free_to_remove(self.geom, &fitted, &group) {
                groups.push((group, first, fitted));
            }
            if groups.len() == 8 {
                break;
            }
        }
        let envelopes = self.scene.departure_spring_bounds(present);
        // The quick poses of every part first, before the grid spends the work limit on one.
        for seed_only in [true, false] {
            for (group, first, fitted) in &groups {
                let mut after = fitted.clone();
                let inside = self.unit(group, fitted);
                for m in (0..present.len()).filter(|&m| inside[m]) {
                    after[m] = false;
                }
                if !self.scene.springs_unchanged(present, &after) {
                    continue;
                }
                let Ok(releases) = self.scene.hold_transition(present, &after) else {
                    continue;
                };
                let Some(mut moving) = advanced::solids(self.geom, self.geom.with_load(group))
                else {
                    continue;
                };
                let Some(hardware) = self.scene.carried_hardware(&inside) else {
                    continue;
                };
                moving.extend(hardware);
                let Some(fixed) = advanced::solids(self.geom, advanced::remaining(&after, &[]))
                else {
                    continue;
                };
                let Some(pivot) = rigid_path::center(&moving) else {
                    continue;
                };
                let axes = group_axes(self.geom, group);
                let mark = backend.arena_mark();
                let path = rigid_path::Search {
                    moving: &moving,
                    fixed: &fixed,
                    envelopes: &envelopes,
                    joints: &[],
                    pivot,
                    preferred: &axes,
                    budget: &self.rigid_budget,
                }
                .find(backend, RigidWaypoint::default(), false, seed_only);
                if let Err(e) = backend.arena_truncate(mark) {
                    return Err(self.warning(&e.message));
                }
                let Some(path) = path else {
                    continue;
                };
                let base = group_base(self.geom, group);
                let inner = if self.pre_assembled(group, fitted) {
                    let Some(inner) = self.subassembly(backend, group, fitted)? else {
                        continue;
                    };
                    Some(inner)
                } else {
                    None
                };
                self.steps.push(StepRec {
                    member: base,
                    candidate: Candidate {
                        axis: [0.0; 3],
                        retraction: 0.0,
                        pre: None,
                    },
                    fastener_path: None,
                    rigid_path: Some(path),
                    hardware: first.clone(),
                    loose: Vec::new(),
                    springs: Vec::new(),
                    releases,
                    group: inner,
                    carriers: Vec::new(),
                    carry: None,
                });
                let result = self.withdraw(backend, after);
                if result.is_ok() || self.exhausted {
                    return result.map(|()| true);
                }
                self.steps.pop();
            }
            let screws: Vec<_> = members
                .iter()
                .copied()
                .filter(|&m| !tried[m] && !self.screws[m].is_empty())
                .take(8)
                .collect();
            for m in screws {
                let mut after = present.to_vec();
                after[m] = false;
                if !self.scene.springs_unchanged(present, &after) {
                    continue;
                }
                let Ok(releases) = self.scene.hold_transition(present, &after) else {
                    continue;
                };
                let mark = backend.arena_mark();
                let planned = self.fastener_lead(backend, present, m).and_then(|lead| {
                    let search = rigid_path::Search {
                        moving: &[(lead.body, lead.bounds)],
                        fixed: &lead.obstacles,
                        envelopes: &lead.springs,
                        joints: &[],
                        pivot: lead.pivot,
                        preferred: &[lead.outward],
                        budget: &self.rigid_budget,
                    };
                    let start = RigidWaypoint {
                        offset: lead.outward.map(|d| d * lead.lead),
                        ..Default::default()
                    };
                    let path = search.find(backend, start, true, seed_only)?;
                    Some((
                        Candidate {
                            axis: lead.outward,
                            retraction: lead.lead,
                            pre: None,
                        },
                        path,
                    ))
                });
                if let Err(e) = backend.arena_truncate(mark) {
                    return Err(self.warning(&e.message));
                }
                let Some((candidate, path)) = planned else {
                    continue;
                };
                self.steps.push(StepRec {
                    member: m,
                    candidate,
                    fastener_path: None,
                    rigid_path: Some(path),
                    hardware: Vec::new(),
                    loose: Vec::new(),
                    springs: Vec::new(),
                    releases,
                    group: None,
                    carriers: Vec::new(),
                    carry: None,
                });
                let result = self.withdraw(backend, after);
                if result.is_ok() || self.exhausted {
                    return result.map(|()| true);
                }
                self.steps.pop();
            }
        }
        Ok(false)
    }

    fn fastener_lead(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        m: usize,
    ) -> Option<FastenerLead> {
        if !self.attached[m].is_empty()
            || self.scene.is_spring_seat(m)
            || self.geom.held(m, present)
            || !self.geom.both_ways[m]
            || !matches!(self.geom.motions.get(m), Some(JointMotion::Straight))
        {
            return None;
        }
        let extra = &self.geom.extra[m];
        if extra.unbuilt
            || extra.carved_self.is_some()
            || !extra.partners.is_empty()
            || !extra.press.is_empty()
            || !extra.locked_by.is_empty()
        {
            return None;
        }
        let mut engaged = self.screws[m]
            .iter()
            .filter(|s| present[s.hole] && present[s.thread]);
        let screw = engaged.next()?;
        if !screw.turns || screw.thread != m || engaged.next().is_some() {
            return None;
        }
        let cut = self
            .geom
            .screw_cuts
            .iter()
            .find(|c| c.hole == screw.hole && c.screw == m)?;
        let lead = screw.disengagement?[0] + FASTENER_EXIT_CLEARANCE_MM;
        let outward = cut.axis.map(|x| -x);
        if !lead.is_finite() || lead <= 0.0 {
            return None;
        }
        let bounds = self.geom.sboxes[m]?;
        let body = self.geom.handles[m];
        let mut obstacles = Vec::new();
        for (o, &is_present) in present.iter().enumerate() {
            if o == m || !is_present {
                continue;
            }
            let whole = (self.geom.handles[o], self.geom.sboxes[o]?);
            let (stationary, b) = if o == cut.hole {
                (cut.out.0, cut.out.1?)
            } else {
                whole
            };
            let checked = continuous_slide_status(
                backend,
                body,
                &bounds,
                stationary,
                &b,
                outward,
                lead,
                PRESS_FIT_ALLOWANCE,
                self.geom.coax.contains(m, o),
            );
            if checked != Status::Pass {
                if crate::ride_assembly::profiling() {
                    eprintln!("[assembly-profile]     mounting search: tilted withdrawal of {} cannot certify its {lead:.3} mm lead past {} ({checked:?})", self.member(m), self.member(o));
                }
                return None;
            }
            obstacles.push(whole);
        }
        if !self
            .scene
            .transition(backend, present, m, outward, lead, true)
            .ok()?
            .is_empty()
        {
            return None;
        }
        let springs = self.scene.departure_spring_bounds(present);
        let tip = (0..3)
            .map(|i| {
                let side = if outward[i] >= 0.0 {
                    bounds.min[i]
                } else {
                    bounds.max[i]
                };
                (side - cut.origin[i]) * outward[i]
            })
            .sum::<f64>();
        let pivot = std::array::from_fn(|i| cut.origin[i] + outward[i] * tip);
        Some(FastenerLead {
            body,
            bounds,
            obstacles,
            springs,
            outward,
            pivot,
            lead,
        })
    }

    fn tilt_fastener(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        m: usize,
    ) -> Option<(Candidate, FastenerPath)> {
        let FastenerLead {
            body,
            bounds,
            obstacles,
            springs,
            outward,
            pivot,
            lead,
        } = self.fastener_lead(backend, present, m)?;
        let scene_bounds: Vec<_> = obstacles
            .iter()
            .map(|&(_, bounds)| bounds)
            .chain(springs.iter().copied())
            .collect();
        let t0 = std::time::Instant::now();
        let path = fastener_path::Search {
            body,
            bounds,
            obstacles: &obstacles,
            scene_bounds: &scene_bounds,
            springs: &springs,
            outward,
            pivot,
            lead,
        }
        .find(backend);
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]     mounting search: tilted withdrawal of {} (lead {lead:.3} mm): {} in {:.2} s",
                self.member(m), if path.is_some() { "certified" } else { "no path found" }, t0.elapsed().as_secs_f64()
            );
        }
        Some((
            Candidate {
                axis: outward,
                retraction: lead,
                pre: None,
            },
            path?,
        ))
    }

    /// Whether closing member `b` leaves by a PLAIN straight withdrawal only, so that a
    /// straight sweep's collision is the whole story: no joint motion (keyed turn, snap
    /// region), no snap partners or presses, no lock, nothing unbuilt — as
    /// [`Self::withdraw`] and [`Self::groups`] require before they move a part — no
    /// printed screw (turned, not pushed), and no connector whose own motion is a turn or a
    /// twist (a bayonet, a joint, a lock, a pivot, a ride, a gear mesh, a flexure), even off
    /// the parent edge where the search does not look. Anything else: the guide-conflict
    /// proof stands down and the search decides.
    fn plain_closer(&self, b: usize) -> bool {
        let geom = self.geom;
        let plain = matches!(geom.motions.get(b), Some(JointMotion::Straight))
            && geom.extra.get(b).is_some_and(|extra| {
                !(extra.unbuilt
                    || extra.carved_self.is_some()
                    || !extra.partners.is_empty()
                    || !extra.press.is_empty()
                    || !extra.locked_by.is_empty())
            });
        let turning = geom.graph.edges.iter().any(|e| {
            (e.a == b || e.b == b)
                && geom.design.connectors.get(e.connector).is_none_or(|c| {
                    c.kind.joint().is_some()
                        || c.kind.screw().is_some()
                        || matches!(
                            c.kind,
                            ConnectorKind::Bayonet { .. }
                                | ConnectorKind::Ball { .. }
                                | ConnectorKind::Hinge { .. }
                                | ConnectorKind::Peg { .. }
                                | ConnectorKind::Lock { .. }
                                | ConnectorKind::Ride { .. }
                                | ConnectorKind::Screw { .. }
                                | ConnectorKind::Flexure { .. }
                                | ConnectorKind::Pivot { .. }
                                | ConnectorKind::GearMesh
                        )
                })
        });
        plain && !turning && self.screws.get(b).is_some_and(Vec::is_empty)
    }

    /// GUIDE CONFLICTS, proven before the search: a printed coil whose guide `g` is a third
    /// part, where the closing member `b` can never leave while `g` is present. Then no
    /// complete withdrawal sequence exists among [`Self::withdraw`]'s moves, and the search
    /// would only spend its budget on orders of the unrelated parts. The proof, for a coil
    /// with first seat `a`:
    ///
    /// - `b` must be withdrawn (it is no fixed part) and only on its own: a spring seat is in
    ///   no group ([`Self::groups`]), and `b` is no attached reference of another part (that
    ///   case is not claimed here); its withdrawal is a plain straight one
    ///   ([`Self::plain_closer`]: else its straight sweep is not its motion and nothing is
    ///   claimed);
    /// - the first seat of every spring `b` closes axially is present when `b` leaves
    ///   ([`crate::spring_mount::Scene::axial_first_seats`]: none can leave before `b`), and
    ///   so are the fixed parts that no other part carries (a carried reference leaves with
    ///   its owner). With `a` present, `b`'s withdrawal opens the coil, and
    ///   `general.rs` `axial_path` accepts that only with `g` present and fastened to `a`
    ///   (held or not: "printed coil guide must be fixed to the first seat during
    ///   installation");
    /// - with `g` and those seats and fixed parts present, every straight candidate of `b` is
    ///   judged rigid `Fail` against one of them — a pair verdict, the same in every state,
    ///   and a row with one failing pair fails ([`LocatedGeom::row_verdict`]) — and its bent
    ///   candidates are never tried for a spring seat. A rigid failure is excused only for a
    ///   torsion hub that is the only spring ([`crate::spring_mount::Scene::torsion_hub`]),
    ///   never next to a printed coil.
    ///
    /// So `b` can leave neither with `g` (collision) nor without it (no guide): among single
    /// parts and pre-assembled groups no order exists, and only a CARRY can mount `b` — its
    /// guides bringing it home through the closing stroke ([`crate::spring_mount::CarryPlan`],
    /// [`Self::withdraw_carry`]). Whether that move is open to `b` depends on `b`, its coils
    /// and their guides alone ([`crate::spring_mount::Scene::carry_rule`]): when it is, no
    /// conflict is claimed and its plan is kept for the search; when the rule refuses it
    /// (witnessed), the conflict is an `E0840` (NO-ORDER); when the rule cannot be proven
    /// either way, a `W0832` (INDETERMINATE). A pair that is only indeterminate proves nothing
    /// and leaves the question to the search. Returns each conflict with its closing member
    /// and guide.
    fn guide_conflicts(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> Result<Vec<(crate::diag::Diagnostic, [usize; 2])>, crate::diag::Diagnostic> {
        let mut found = Vec::new();
        // The carry rule per closing member, once.
        let mut rules: BTreeMap<usize, Result<(), crate::spring_mount::CarryRefusal>> =
            BTreeMap::new();
        for (i, a, b, g) in self.scene.third_part_coil_guides() {
            // (What is on the ground stays with it.)
            let carried = |m: usize| self.attached[1..].iter().any(|group| group.contains(&m));
            let here = |m: usize| present.get(m).copied().unwrap_or(false);
            if self.fixed[b]
                || ![a, b, g].into_iter().all(here)
                || carried(b)
                || self.attached[b].contains(&g)
            {
                continue;
            }
            let Some(candidates) = self.geom.cands.get(b) else {
                continue;
            };
            let straight: Vec<usize> = (0..candidates.len())
                .filter(|&k| candidates[k].pre.is_none())
                .collect();
            if straight.is_empty() || !self.plain_closer(b) {
                continue;
            }
            // The parts present whenever `b` leaves with `g` in: `g`, the first seats of the
            // springs `b` closes axially, the fixed parts — never one of `b`'s references, and
            // never a reference carried by another part (fixed only as a target of its own:
            // it leaves with its owner, possibly before `b`).
            let mut stay: Vec<usize> = std::iter::once(g)
                .chain(self.scene.axial_first_seats(b))
                .chain((0..present.len()).filter(|&m| self.fixed[m] && !carried(m)))
                .filter(|&m| m != b && here(m) && !self.attached[b].contains(&m))
                .collect();
            stay.sort_unstable();
            stay.dedup();
            let mv = *self.movers[b].get_or_insert_with(|| self.geom.mover(backend, b));
            // A tainted mover is swept on stand-in geometry (an uncarved snap, an unturned
            // key): its collisions witness nothing.
            if mv.taint {
                continue;
            }
            let geom = self.geom;
            let mark = backend.arena_mark();
            // Per straight candidate: the first staying part it is proven to collide with.
            let mut obstacles = Vec::with_capacity(straight.len());
            'candidates: for &k in &straight {
                for &o in &stay {
                    let mut alone = vec![false; present.len()];
                    alone[o] = true;
                    let row = geom.row_verdict(
                        backend,
                        &mut self.rigid_pairs[k],
                        b,
                        &alone,
                        Status::Pass,
                        &|o| geom.mover_specs(&mv, b, k, o, &self.screws[b]),
                    );
                    if row == Status::Fail {
                        obstacles.push((candidates[k].axis, o));
                        continue 'candidates;
                    }
                }
                break;
            }
            if let Err(e) = backend.arena_truncate(mark) {
                return Err(self.warning(&e.message));
            }
            if obstacles.len() != straight.len() {
                continue;
            }
            let ways = obstacles
                .iter()
                .map(|&(axis, o)| {
                    format!(
                        "going in {} it meets {}",
                        crate::mounting::direction_words(axis.map(|x| -x)),
                        self.member(o)
                    )
                })
                .collect::<Vec<_>>()
                .join("; ");
            let rule = match rules.get(&b) {
                Some(rule) => rule.clone(),
                None => {
                    let names = &self.names;
                    let name = |m: usize| format!("`{}` (member #{m})", names[m]);
                    let mark = backend.arena_mark();
                    let rule = self.scene.carry_rule(backend, b, &name);
                    if let Err(e) = backend.arena_truncate(mark) {
                        return Err(self.warning(&e.message));
                    }
                    let rule = rule.map(|plan| {
                        self.carry_plans.insert(b, plan);
                    });
                    rules.insert(b, rule.clone());
                    rule
                }
            };
            let Err(refusal) = rule else {
                // The guides can carry `b` in: the search tries it.
                continue;
            };
            let (seat, closer, guide) = (self.member(a), self.member(b), self.member(g));
            let site = self.scene.general_site(i);
            let conflict = format!(
                "{closer} may compress printed coil spring #{site} only with its guide {guide} \
                 already fastened to the first seat {seat}, but with {guide} in, {closer} cannot \
                 go in ({ways})"
            );
            let carry = format!(
                "its guides carrying {closer} in (each in through it and its relaxed coil, then \
                 all home together through the closing stroke)"
            );
            let (why, code) = if refusal.witnessed {
                (
                    format!(
                        "no mounting order among datum's moves: {conflict}; and not by {carry}: {}",
                        refusal.why
                    ),
                    "E0840",
                )
            } else {
                (
                    format!(
                        "no mounting order among single parts and pre-assembled groups: \
                         {conflict}; and {carry} is not proven: {}",
                        refusal.why
                    ),
                    "W0832",
                )
            };
            let diagnostic = self.scene.general_diagnostic(i, why, code);
            found.push((diagnostic, [b, g]));
        }
        Ok(found)
    }

    /// SUBASSEMBLY withdrawal: take a group of present parts out as ONE rigid unit — in
    /// the mounting order it is put together on its own first and goes in as a whole (the
    /// halves of a split plate with the screws through both, which no single part can leave).
    ///
    /// The groups are the connected components of the present parts under the fastening
    /// connectors ([`binds`]: screws, bonds, bolts, panel mounts, dovetails, pegs, locks,
    /// bayonets) — so no fastener joins a group to a part that stays — without a fixed part,
    /// a spring seat or a member whose withdrawal is not a
    /// plain straight one. What is aboard its members ([`aboard`]) goes along. A group leaves along a straight axis (its members' straight
    /// candidate axes, then the world axes): every member's sweep along it, over its own
    /// retraction (past the whole assembly's extent), is certified clear of every present
    /// part outside the group — on the sampled sweeps and CONTINUOUSLY
    /// ([`continuous_slide_status`]) — (moving together, the members never move relative to
    /// each other), and so is the hardware fastening them to each other (bolts, washers, panel
    /// nuts put in on the bench: [`crate::spring_mount::Scene::carried_hardware`], measured
    /// and swept along the axis, also past the installed coils; past an installed general
    /// spring it is not certified), the installed springs are cleared as for a single part,
    /// and the group itself
    /// must be pre-assemblable: the same search on the group alone, its base fixed
    /// ([`Self::subassembly`]). Only groups whose withdrawal begins a hold (`hold`) or not are
    /// tried. `tried` lists the groups already descended into in this state (one try per
    /// group: the remainder is the same for every axis). Returns `Ok(true)` when a group
    /// withdrawal led to a complete order; the failures of descended ones go to `errors`.
    /// Not inside a subassembly's own search (no nesting).
    fn withdraw_groups(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        hold: bool,
        tried: &mut Vec<Vec<usize>>,
        errors: &mut Vec<crate::diag::Diagnostic>,
    ) -> Result<bool, crate::diag::Diagnostic> {
        if self.sub_base.is_some() {
            return Ok(false);
        }
        let geom = self.geom;
        let n = present.len();
        for group in self.groups(present) {
            if tried.contains(&group) {
                continue;
            }
            let Some((first, fitted)) = self.loosen(backend, &group, present) else {
                continue;
            };
            let mut after = fitted.clone();
            let inside = self.unit(&group, &fitted);
            for g in (0..n).filter(|&g| inside[g]) {
                after[g] = false;
            }
            if self.scene.begins_hold(present, &after) != hold {
                continue;
            }
            // Unmeasured carried hardware: no withdrawal of this group is certified.
            let Some(carried) = self.scene.carried_hardware(&inside) else {
                continue;
            };
            for axis in group_axes(geom, &group) {
                let retraction = |i: usize| retraction_along(&geom.boxes, &geom.boxes[i], axis);
                let key = axis.map(f64::to_bits);
                let mut memo = self
                    .group_pairs
                    .remove(&key)
                    .unwrap_or_else(|| PairMemo::new(n));
                let mark = backend.arena_mark();
                let mut status = Status::Pass;
                let moving = self.geom.with_load(&group);
                for &i in &moving {
                    let r = retraction(i);
                    let row = geom.row_verdict(backend, &mut memo, i, &after, Status::Pass, &|o| {
                        PairSpecs {
                            twist: None,
                            sweeps: geom.group_specs(i, o, axis, r),
                        }
                    });
                    status = worst(status, row);
                    if status != Status::Pass {
                        break;
                    }
                }
                self.group_pairs.insert(key, memo);
                // The sweeps above are SAMPLED (their near-seat refinement covers the first
                // step only): a thin rib between two later samples would pass. Every member is
                // also certified CONTINUOUSLY against every part that stays (sliding contacts
                // split at their planes). A member's COAXIAL seat on such a part is excused
                // exactly as the samples excuse it (`group_specs`, and a single part's
                // `pair_specs`): at the seat pose of that pair only. Its overlap there is the
                // declared shaft-in-bore fit — checked when the design is checked (the seats'
                // nominal diameters unify, E0407, and the fit classes form a fit, E0408) and
                // excused at the seat by the collision check (`CoaxialPairs`); every other
                // pose of the pair, and every other pair, is certified.
                if status == Status::Pass {
                    'members: for &i in &moving {
                        let r = retraction(i);
                        for o in (0..n).filter(|&o| after[o]) {
                            let slide_key = (i, o, key, r.to_bits());
                            let st = match self.group_slides.get(&slide_key) {
                                Some(&st) => st,
                                None => {
                                    let st = match (geom.sboxes[i], geom.sboxes[o]) {
                                        (Some(mb), Some(sb)) => continuous_slide_status(
                                            backend,
                                            geom.handles[i],
                                            &mb,
                                            geom.handles[o],
                                            &sb,
                                            axis,
                                            r,
                                            PRESS_FIT_ALLOWANCE,
                                            geom.coax.contains(i, o),
                                        ),
                                        _ => Status::Indeterminate,
                                    };
                                    self.group_slides.insert(slide_key, st);
                                    st
                                }
                            };
                            status = worst(status, st);
                            if status != Status::Pass {
                                break 'members;
                            }
                        }
                    }
                }
                // The hardware fastening the group's members to each other was put in on the
                // bench: it moves with them, swept like a member.
                if status == Status::Pass {
                    for &(handle, bounds) in &carried {
                        let travel = retraction_along(&geom.boxes, &bounds, axis);
                        for o in (0..n).filter(|&o| after[o]) {
                            status = worst(
                                status,
                                continuous_translation_status(
                                    backend,
                                    handle,
                                    geom.handles[o],
                                    (bounds, geom.boxes[o]),
                                    axis,
                                    travel,
                                ),
                            );
                            if status != Status::Pass {
                                break;
                            }
                        }
                        if status != Status::Pass
                            || self
                                .scene
                                .solid_withdrawal_clear(
                                    backend,
                                    &fitted,
                                    (handle, bounds),
                                    axis,
                                    travel,
                                )
                                .is_err()
                        {
                            status = worst(status, Status::Indeterminate);
                            break;
                        }
                    }
                }
                let springs_clear = status == Status::Pass
                    && moving.iter().all(|&i| {
                        self.scene
                            .transition(backend, &fitted, i, axis, retraction(i), true)
                            .is_ok_and(|steps| steps.is_empty())
                    });
                if let Err(e) = backend.arena_truncate(mark) {
                    return Err(self.warning(&e.message));
                }
                if !springs_clear {
                    continue;
                }
                // The holds and the group's own assembly depend on the group alone: one
                // try for every axis.
                let Ok(releases) = self.scene.hold_transition(present, &after) else {
                    break;
                };
                let Some(inner) = self.subassembly(backend, &group, &fitted)? else {
                    break;
                };
                let base = group_base(geom, &group);
                let travel = moving.iter().map(|&i| retraction(i)).fold(0.0, f64::max);
                tried.push(group.clone());
                self.steps.push(StepRec {
                    member: base,
                    candidate: Candidate {
                        axis,
                        retraction: travel,
                        pre: None,
                    },
                    fastener_path: None,
                    rigid_path: None,
                    hardware: first,
                    loose: Vec::new(),
                    springs: Vec::new(),
                    releases,
                    group: Some(inner),
                    carriers: Vec::new(),
                    carry: None,
                });
                match self.withdraw(backend, after) {
                    Ok(()) => return Ok(true),
                    Err(d) if self.exhausted => return Err(d),
                    Err(d) => {
                        self.steps.pop();
                        errors.push(d);
                    }
                }
                break;
            }
        }
        Ok(false)
    }

    /// CARRY withdrawal ([`crate::spring_mount::CarryPlan`]): in the mounting order the
    /// closing member `b` goes in to one stroke short of its seat with its coils relaxed and is
    /// held there, each guide that carries it goes in through `b` and its coil until its stop
    /// meets `b`, and `b` and its guides go home together through the closing stroke. Here,
    /// in reverse, the unit leaves at once. The unit is made of UNITS that each move as one:
    /// `b`'s fastened group ([`Self::closer_group`]) and the CARRIER GROUPS
    /// ([`Self::carrier_groups`]) — a guide with the present parts fastened to it (a plate
    /// resting on the shoulders of two guides and screwed to both), put together on the bench
    /// and threaded in as one. For a carry open to `b` ([`Self::guide_conflicts`]) whose unit
    /// is in `present` — no fixed, carried or carrying member, every one plain
    /// ([`Self::plain`]), no printed screw engaged across two units, the coils ready
    /// ([`crate::spring_mount::Scene::carry_ready`]) and the hold transition allowed — it
    /// certifies, each member swept straight along the carry's axis from its finished pose on
    /// the sampled sweeps and CONTINUOUSLY ([`Self::translation_clear`]):
    ///
    /// - the STROKE: every member of the unit over the stroke, against every present part
    ///   outside it;
    /// - `b`'s approach: every member of its group over its retraction past the assembly,
    ///   against the parts outside the unit (its guides are not in yet; the path from one
    ///   stroke out is part of it);
    /// - each carrier group's approach: every one of its members over the group's threading
    ///   travel (its box union's retraction plus the stroke — they move together), against
    ///   every present part outside THAT group — the parts that stay at their finished poses
    ///   (its path from its stop pose out is part of it), and `b`'s group and the other
    ///   carrier groups at their stroke-out poses (relative to them it moves over the
    ///   retraction at most);
    /// - the hardware each unit carries in ([`Self::carried_hardware`]), swept like a member;
    /// - the coils' envelopes ([`crate::spring_mount::Scene::carry_coils`]);
    /// - and every unit of more than one member is pre-assemblable on its own
    ///   ([`Self::subassembly`]).
    ///
    /// Returns `Ok(true)` when a carry led to a complete order; a failure after the descent
    /// goes to `errors`, the first refused sweep to `refused`.
    fn withdraw_carry(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        errors: &mut Vec<crate::diag::Diagnostic>,
        refused: &mut Option<crate::diag::Diagnostic>,
    ) -> Result<bool, crate::diag::Diagnostic> {
        if self.sub_base.is_some() {
            return Ok(false);
        }
        let geom = self.geom;
        let n = present.len();
        let plans: Vec<crate::spring_mount::CarryPlan> =
            self.carry_plans.values().cloned().collect();
        for plan in plans {
            let b = plan.closer;
            let here = |m: usize| present.get(m).copied().unwrap_or(false);
            if let Some(&m) = std::iter::once(&b)
                .chain(&plan.carriers)
                .find(|&&m| !here(m))
            {
                // Not this state's move (a carrier is out before its closer): nothing to report.
                if crate::ride_assembly::profiling() {
                    eprintln!(
                        "[assembly-profile]     mounting search: no carry of #{b} at depth {}: \
                         #{m} is out",
                        self.steps.len()
                    );
                }
                continue;
            }
            // The closer's GROUP: the closer and the present parts fastened to it (not
            // through a carrier) — put together on its own first, it goes in as one unit.
            let Some(group) = self.closer_group(present, b, &plan.carriers) else {
                self.skip_carry(b, "a carrier or a fixed part is fastened to it", refused);
                continue;
            };
            // The CARRIER GROUPS: each guide with the present parts fastened to it goes in as
            // one pre-assembled unit (today's single guide is a group of one).
            let Some(carrier_groups) = self.carrier_groups(present, b, &group, &plan.carriers)
            else {
                self.skip_carry(
                    b,
                    "a guide is fastened to the closing member's own group",
                    refused,
                );
                continue;
            };
            // Prefer a diagnosed obstruction with the resting riders still fastened to
            // their guides over a later stall after dismantling that carrier group.
            let riding = geom
                .graph
                .edges
                .iter()
                .filter(|e| {
                    plan.carriers.contains(&e.a)
                        && matches!(
                            geom.design.connectors[e.connector].kind,
                            ConnectorKind::Rest { .. }
                        )
                        && carrier_groups
                            .iter()
                            .any(|g| g.contains(&e.a) && g.contains(&e.b))
                })
                .count();
            // The carry's UNITS, each moving as one: the closer's group, then the carrier
            // groups in the order they go in.
            let units: Vec<Vec<usize>> = std::iter::once(group.clone())
                .chain(carrier_groups.iter().cloned())
                .collect();
            let unit_of = |m: usize| units.iter().position(|u| u.contains(&m));
            let unit: Vec<usize> = units.iter().flatten().copied().collect();
            let Some((first, fitted)) = self.loosen(backend, &unit, present) else {
                self.skip_carry(b, "hardware on it cannot go in after it", refused);
                continue;
            };
            let (whole, present) = (present, &fitted[..]);
            // (Each unit with the hardware between its own members.)
            let inside: Vec<bool> = units
                .iter()
                .map(|u| self.unit(u, present))
                .reduce(|a, b| a.iter().zip(&b).map(|(x, y)| *x || *y).collect())
                .unwrap_or_default();
            let carried = |m: usize| self.attached.iter().any(|g| g.contains(&m));
            if let Some(&m) = unit.iter().find(|&&m| {
                self.fixed[m]
                    || carried(m)
                    || !self.attached[m].is_empty()
                    || !self.plain(m)
                    || (m != b && self.scene.is_spring_seat(m))
            }) {
                let why = format!(
                    "{} is fixed, attached, not plain or another spring's seat",
                    self.member(m)
                );
                self.skip_carry(b, &why, refused);
                continue;
            }
            if let Some(&m) = unit.iter().find(|&&m| {
                self.screws[m].iter().any(|s| {
                    here(s.hole)
                        && here(s.thread)
                        && !(unit_of(s.hole).is_some() && unit_of(s.hole) == unit_of(s.thread))
                })
            }) {
                let why = format!("{} is still in a printed thread", self.member(m));
                self.skip_carry(b, &why, refused);
                continue;
            }
            if !self.scene.carry_ready(present, &plan, &units) {
                self.skip_carry(
                    b,
                    "its coils are not ready (another spring installed or a leaf standing, \
                     hardware between units or outside its unit, or no hold)",
                    refused,
                );
                continue;
            }
            // Every unit's own hardware (bolts, panel nuts): installed while that unit is put
            // together, it comes in with it.
            let mut hardware: Vec<Vec<(Handle, BBox)>> = Vec::with_capacity(units.len());
            for u in &units {
                match self.scene.carried_hardware(&self.unit(u, present)) {
                    Some(items) => hardware.push(items),
                    None => break,
                }
            }
            if hardware.len() < units.len() {
                self.skip_carry(b, "the hardware carried in with it is unmeasured", refused);
                continue;
            }
            let mut after = present.to_vec();
            for m in (0..n).filter(|&m| inside[m]) {
                after[m] = false;
            }
            let Ok(releases) = self.scene.hold_transition(whole, &after) else {
                self.skip_carry(b, "the hold it needs is refused", refused);
                continue;
            };
            let axis = plan.axis;
            let stroke = plan.stroke;
            let outside: Vec<bool> = (0..n).map(|o| present[o] && !inside[o]).collect();
            let Some(staying_hardware) = self.scene.carried_hardware(&outside) else {
                self.skip_carry(b, "the hardware outside the carry is unmeasured", refused);
                continue;
            };
            let reach: Vec<BBox> = geom
                .boxes
                .iter()
                .copied()
                .chain(hardware.iter().flatten().map(|&(_, bounds)| bounds))
                .chain(staying_hardware.iter().map(|&(_, bounds)| bounds))
                .collect();
            let travels: Vec<f64> = units
                .iter()
                .zip(&hardware)
                .map(|(members, hardware)| {
                    let mut bounds = box_union(&geom.boxes, members);
                    for &(_, h) in hardware {
                        for i in 0..3 {
                            bounds.min[i] = bounds.min[i].min(h.min[i]);
                            bounds.max[i] = bounds.max[i].max(h.max[i]);
                        }
                    }
                    retraction_along(&reach, &bounds, axis) + stroke
                })
                .collect();
            let approach = travels[0];
            // Against stationary geometry the stroke and approach use the same path.
            // Earlier units stand one stroke out when the next unit threads through them.
            let mut sweeps: Vec<_> = unit
                .iter()
                .map(|&member| CarrySweep {
                    member,
                    travel: stroke,
                    against: outside.clone(),
                    what: "the carry stroke",
                    with: Vec::new(),
                })
                .collect();
            for (i, members) in units.iter().enumerate() {
                let earlier: Vec<bool> =
                    (0..n).map(|m| unit_of(m).is_some_and(|u| u < i)).collect();
                for &m in members {
                    let what = if i == 0 {
                        "the approach to its carried start"
                    } else {
                        "the approach through the closing member"
                    };
                    sweeps.push(CarrySweep {
                        member: m,
                        travel: travels[i],
                        against: outside.clone(),
                        what,
                        with: members.iter().copied().filter(|&x| x != m).collect(),
                    });
                    if i > 0 {
                        sweeps.push(CarrySweep {
                            member: m,
                            travel: travels[i] - stroke,
                            against: earlier.clone(),
                            what,
                            with: members.iter().copied().filter(|&x| x != m).collect(),
                        });
                    }
                }
            }
            let mut failure = None;
            for sweep in &sweeps {
                let (status, obstacle) = self.translation_clear(
                    backend,
                    sweep.member,
                    axis,
                    sweep.travel,
                    &sweep.against,
                )?;
                if status == Status::Fail {
                    if let Some(o) = obstacle.filter(|&o| outside[o] && !self.fixed[o]) {
                        self.carry_blockers.entry(b).or_default().insert(o);
                    }
                }
                if status != Status::Pass {
                    let verb = if status == Status::Fail {
                        "collides with"
                    } else {
                        "could not be measured against"
                    };
                    let mut message = format!(
                        "{} of {} ({} mm {}) {verb}",
                        sweep.what,
                        self.member(sweep.member),
                        crate::mounting::fmt(sweep.travel),
                        crate::mounting::direction_words(axis.map(|x| -x)),
                    );
                    match obstacle {
                        Some(o) => message.push_str(&format!(" {}", self.member(o))),
                        None => message.push_str(" a present part"),
                    }
                    if !sweep.with.is_empty() {
                        let with: Vec<String> =
                            sweep.with.iter().map(|&x| self.member(x)).collect();
                        message.push_str(&format!(
                            " (it comes in pre-assembled with {})",
                            crate::mounting::and_list(&with)
                        ));
                    }
                    failure = Some(self.warning(&message));
                    break;
                }
            }
            // Check the same paths for pairs containing hardware. Seated hardware inside
            // a bench-assembled unit moves rigidly with its members.
            let mark = backend.arena_mark();
            if failure.is_none() {
                'hardware: for (i, members) in units.iter().enumerate() {
                    let owner = self.member(if i == 0 { b } else { group_base(geom, members) });
                    for &(handle, bounds) in &hardware[i] {
                        for o in (0..n).filter(|&o| outside[o] || unit_of(o).is_some_and(|u| u < i))
                        {
                            let travel = if outside[o] {
                                travels[i]
                            } else {
                                travels[i] - stroke
                            };
                            if continuous_translation_status(
                                backend,
                                handle,
                                geom.handles[o],
                                (bounds, geom.boxes[o]),
                                axis,
                                travel,
                            ) != Status::Pass
                            {
                                failure = Some(self.warning(&format!(
                                    "the hardware carried in with {owner} is not certified clear of {}",
                                    self.member(o)
                                )));
                                break 'hardware;
                            }
                        }
                    }
                    let parts = members
                        .iter()
                        .map(|&m| (geom.handles[m], geom.boxes[m], self.member(m)));
                    let fittings = hardware[i]
                        .iter()
                        .map(|&(h, b)| (h, b, format!("the hardware carried in with {owner}")));
                    for (handle, bounds, moving) in parts.chain(fittings) {
                        for (fixed, travel, stationary) in std::iter::once((
                            &staying_hardware,
                            travels[i],
                            "installed hardware".to_owned(),
                        ))
                        .chain(hardware[..i].iter().enumerate().map(|(j, h)| {
                            let owner = if j == 0 {
                                b
                            } else {
                                group_base(geom, &units[j])
                            };
                            (
                                h,
                                travels[i] - stroke,
                                format!("the hardware carried in with {}", self.member(owner)),
                            )
                        })) {
                            for &(other, other_bounds) in fixed {
                                if continuous_translation_status(
                                    backend,
                                    handle,
                                    other,
                                    (bounds, other_bounds),
                                    axis,
                                    travel,
                                ) != Status::Pass
                                {
                                    failure = Some(self.warning(&format!(
                                        "{moving} is not certified clear of {stationary} during the carry"
                                    )));
                                    break 'hardware;
                                }
                            }
                        }
                    }
                }
            }
            if let Err(e) = backend.arena_truncate(mark) {
                return Err(self.warning(&e.message));
            }
            if let Some(d) = failure {
                self.refuse_carry(b, riding, &d);
                refused.get_or_insert(d);
                continue;
            }
            let mark = backend.arena_mark();
            // Every member of the unit with the travel of the unit it moves with.
            let moves: Vec<(usize, f64)> = units
                .iter()
                .zip(&travels)
                .flat_map(|(members, &travel)| members.iter().map(move |&m| (m, travel)))
                .collect();
            let coils = self
                .scene
                .carry_coils(backend, present, &plan, &inside, approach, &moves);
            if let Err(e) = backend.arena_truncate(mark) {
                return Err(self.warning(&e.message));
            }
            let springs = match coils {
                Ok(springs) => springs,
                Err(d) => {
                    self.refuse_carry(b, riding, &d);
                    refused.get_or_insert(d);
                    continue;
                }
            };
            // A group must be pre-assemblable on its own.
            let (base, inner) = if self.pre_assembled(&group, present) {
                match self.subassembly(backend, &group, present)? {
                    Some(inner) => (group_base(geom, &group), Some(inner)),
                    None => {
                        let d = self.warning(&format!(
                            "the parts fastened to {} cannot be put together with it on their own",
                            self.member(b)
                        ));
                        self.refuse_carry(b, riding, &d);
                        refused.get_or_insert(d);
                        continue;
                    }
                }
            } else {
                (b, None)
            };
            // So must every CARRIER GROUP: the person puts it together on the bench and threads
            // it in as one (a single guide goes in on its own).
            let mut carriers: Vec<(usize, Option<Withdrawn>)> =
                Vec::with_capacity(carrier_groups.len());
            let mut unproven = None;
            for cg in &carrier_groups {
                if !self.pre_assembled(cg, present) {
                    carriers.push((cg[0], None));
                    continue;
                }
                match self.subassembly(backend, cg, present)? {
                    Some(inner) => carriers.push((group_base(geom, cg), Some(inner))),
                    None => {
                        let who: Vec<String> = cg.iter().map(|&m| self.member(m)).collect();
                        unproven = Some(self.warning(&format!(
                            "{}, fastened to each other, cannot be put together on their own",
                            crate::mounting::and_list(&who)
                        )));
                        break;
                    }
                }
            }
            if let Some(d) = unproven {
                self.refuse_carry(b, riding, &d);
                refused.get_or_insert(d);
                continue;
            }
            self.steps.push(StepRec {
                member: base,
                candidate: Candidate {
                    axis,
                    retraction: approach,
                    pre: None,
                },
                fastener_path: None,
                rigid_path: None,
                hardware: first,
                loose: Vec::new(),
                springs,
                releases,
                group: inner,
                carriers,
                carry: Some(Carry {
                    closer: b,
                    carriers: plan.carriers.clone(),
                    stroke,
                    threads: plan.threads.clone(),
                    // Filled in mounting order by the read-back ([`Mounted::extend`]).
                    carrier_groups: Vec::new(),
                    center_coils: plan.center_coils,
                }),
            });
            match self.withdraw(backend, after) {
                Ok(()) => return Ok(true),
                Err(d) if self.exhausted => return Err(d),
                Err(d) => {
                    self.steps.pop();
                    errors.push(d);
                }
            }
        }
        Ok(false)
    }

    /// A carry of closing member `b` that is open here but not tried, for reason `why`: never
    /// silent — recorded like a refused sweep ([`Self::refuse_carry`], `refused`), so a stall
    /// that only this carry could pass stays unproven (`W0832`) instead of taking a witnessed
    /// diagnostic of another member.
    fn skip_carry(&mut self, b: usize, why: &str, refused: &mut Option<crate::diag::Diagnostic>) {
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]     mounting search: no carry of #{b} at depth {}: {why}",
                self.steps.len()
            );
        }
        let d = self.warning(&format!(
            "the carry of {} is not tried here: {why}",
            self.member(b)
        ));
        self.refuse_carry(b, 0, &d);
        refused.get_or_insert(d);
    }

    /// Record the carry obstruction, taking into account which riders still travel with
    /// the guides ([`Self::carry_refusals`]).
    fn refuse_carry(&mut self, b: usize, riders: usize, d: &crate::diag::Diagnostic) {
        let depth = self.steps.len();
        let progress = (riders, depth);
        if self
            .carry_refusals
            .get(&b)
            .is_none_or(|&(best, _)| progress > best)
        {
            if crate::ride_assembly::profiling() {
                eprintln!(
                    "[assembly-profile]     mounting search: carry of #{b} at depth {depth}: {}",
                    d.message
                );
            }
            self.carry_refusals.insert(b, (progress, d.clone()));
        }
    }

    /// The closing member `b`'s fastened GROUP in `present` ([`Self::withdraw_carry`]): `b`
    /// and every present part joined to it through fastening connectors ([`binds`]) without
    /// passing a carrier, ascending — or `None` when a carrier or a fixed part is in it.
    fn closer_group(&self, present: &[bool], b: usize, carriers: &[usize]) -> Option<Vec<usize>> {
        let n = present.len();
        let mut inside = vec![false; n];
        inside[b] = true;
        let mut todo = vec![b];
        while let Some(m) = todo.pop() {
            for e in &self.geom.graph.edges {
                if !(e.a == m || e.b == m) {
                    continue;
                }
                let other = if e.a == m { e.b } else { e.a };
                let fastened = self.geom.joined(e, present)
                    && self
                        .geom
                        .design
                        .connectors
                        .get(e.connector)
                        .is_some_and(|c| binds(c.kind));
                if !fastened || other >= n || !present[other] || inside[other] {
                    continue;
                }
                if carriers.contains(&other) || self.fixed[other] {
                    return None;
                }
                inside[other] = true;
                todo.push(other);
            }
        }
        Some((0..n).filter(|&m| inside[m]).collect())
    }

    /// Try a witnessed obstruction and the pins or screws that hold it before
    /// dismantling unrelated parts. All withdrawals still go through their sweeps.
    fn carry_blocker_priority(&self, present: &[bool]) -> Vec<bool> {
        let mut priority = vec![false; present.len()];
        if self.sub_base.is_some() {
            return priority;
        }
        for (&closer, blockers) in &self.carry_blockers {
            if !present[closer] {
                continue;
            }
            for &m in blockers.iter().filter(|&&m| present[m]) {
                priority[m] = true;
                for e in &self.geom.graph.edges {
                    let kind = self.geom.design.connectors[e.connector].kind;
                    if e.b == m && matches!(kind, ConnectorKind::Pivot { .. }) {
                        priority[e.a] = true;
                    } else if e.a == m && kind.screw().is_some() {
                        priority[e.b] = true;
                    }
                }
            }
        }
        priority
    }

    /// Keep a rider that rests on a guide, and the fasteners holding it to the guide,
    /// available for the carry. Stop the walk at the guides: a head screw or a foot
    /// fitting on the opposite side of one may have to come out before the carry.
    fn carrier_priority(&self, present: &[bool]) -> Vec<bool> {
        let mut deferred = vec![false; present.len()];
        if self.sub_base.is_some() {
            return deferred;
        }
        let edges = &self.geom.graph.edges;
        let connectors = &self.geom.design.connectors;
        for plan in self.carry_plans.values() {
            if !present[plan.closer] || !plan.carriers.iter().all(|&g| present[g]) {
                continue;
            }
            let Some(groups) =
                self.carrier_groups(present, plan.closer, &[plan.closer], &plan.carriers)
            else {
                continue;
            };
            for group in groups.iter().filter(|group| group.len() > 1) {
                let mut riders: Vec<_> = edges
                    .iter()
                    .filter(|e| {
                        plan.carriers.contains(&e.a)
                            && group.contains(&e.b)
                            && matches!(connectors[e.connector].kind, ConnectorKind::Rest { .. })
                    })
                    .map(|e| e.b)
                    .collect();
                for &g in group.iter().filter(|g| plan.carriers.contains(g)) {
                    deferred[g] = true;
                }
                while let Some(m) = riders.pop() {
                    if std::mem::replace(&mut deferred[m], true) {
                        continue;
                    }
                    riders.extend(edges.iter().filter_map(|e| {
                        let other = if e.a == m {
                            e.b
                        } else if e.b == m {
                            e.a
                        } else {
                            return None;
                        };
                        (group.contains(&other)
                            && !deferred[other]
                            && binds(connectors[e.connector].kind))
                        .then_some(other)
                    }));
                }
            }
        }
        deferred
    }

    /// The CARRIER GROUPS of a carry in `present` ([`Self::withdraw_carry`]): one group per
    /// connected component of `carriers` under the fastening relation ([`binds`]), each with
    /// every present part reachable from it through fastenings without passing a fixed part
    /// (the first seats the guides are fastened to) — the unit the person puts together on the
    /// bench and threads in as one. A guide fastened to nothing else is a group of one, as
    /// every guide was before. Each group ascending, the groups in the order of their first
    /// guide; `None` when a guide is fastened to the closer's own `group` (no carry: the
    /// closing member would have to come in with its guide).
    fn carrier_groups(
        &self,
        present: &[bool],
        closer: usize,
        group: &[usize],
        carriers: &[usize],
    ) -> Option<Vec<Vec<usize>>> {
        let n = present.len();
        let seats = self.scene.axial_first_seats(closer);
        let mut seen = vec![false; n];
        let mut groups: Vec<Vec<usize>> = Vec::with_capacity(carriers.len());
        for &c in carriers {
            if c >= n || seen[c] {
                continue;
            }
            let mut inside = vec![false; n];
            inside[c] = true;
            seen[c] = true;
            let mut todo = vec![c];
            while let Some(m) = todo.pop() {
                for e in &self.geom.graph.edges {
                    if !(e.a == m || e.b == m) {
                        continue;
                    }
                    let other = if e.a == m { e.b } else { e.a };
                    let fastened = self.geom.joined(e, present)
                        && self
                            .geom
                            .design
                            .connectors
                            .get(e.connector)
                            .is_some_and(|k| binds(k.kind));
                    if !fastened || other >= n || !present[other] || inside[other] {
                        continue;
                    }
                    if group.contains(&other) {
                        return None;
                    }
                    // A fixed part (a first seat) is no rider: the guides are fastened to it
                    // after the carry, and the fastening is not traversed.
                    if self.fixed[other] || seats.contains(&other) {
                        continue;
                    }
                    inside[other] = true;
                    seen[other] = true;
                    todo.push(other);
                }
            }
            groups.push((0..n).filter(|&m| inside[m]).collect());
        }
        Some(groups)
    }

    /// Member `m` translated `travel` mm along `axis` from its finished pose, against every
    /// member in `against`: its sampled sweeps ([`LocatedGeom::group_specs`], memo by axis
    /// and travel) and then CONTINUOUSLY ([`continuous_slide_status`]) — the verdict and,
    /// when it is not `Pass`, the member that decided it.
    fn translation_clear(
        &mut self,
        backend: &mut impl GeometryBackend,
        m: usize,
        axis: [f64; 3],
        travel: f64,
        against: &[bool],
    ) -> Result<(Status, Option<usize>), crate::diag::Diagnostic> {
        let geom = self.geom;
        let n = against.len();
        let key = (axis.map(f64::to_bits), travel.to_bits());
        let mut memo = self
            .carry_pairs
            .remove(&key)
            .unwrap_or_else(|| PairMemo::new(n));
        let mark = backend.arena_mark();
        let row = geom.row_verdict(backend, &mut memo, m, against, Status::Pass, &|o| {
            PairSpecs {
                twist: None,
                sweeps: geom.group_specs(m, o, axis, travel),
            }
        });
        let obstacle = (row != Status::Pass)
            .then(|| (0..n).find(|&o| o != m && against[o] && memo.get(m, o) == Some(row)))
            .flatten();
        self.carry_pairs.insert(key, memo);
        let mut verdict = (row, obstacle);
        if row == Status::Pass {
            for o in (0..n).filter(|&o| o != m && against[o]) {
                let slide_key = (m, o, key.0, key.1);
                let st = match self.group_slides.get(&slide_key) {
                    Some(&st) => st,
                    None => {
                        let st = match (geom.sboxes[m], geom.sboxes[o]) {
                            (Some(mb), Some(sb)) => continuous_slide_status(
                                backend,
                                geom.handles[m],
                                &mb,
                                geom.handles[o],
                                &sb,
                                axis,
                                travel,
                                PRESS_FIT_ALLOWANCE,
                                geom.coax.contains(m, o),
                            ),
                            _ => Status::Indeterminate,
                        };
                        self.group_slides.insert(slide_key, st);
                        st
                    }
                };
                if st != Status::Pass {
                    verdict = (st, Some(o));
                    break;
                }
            }
        }
        if let Err(e) = backend.arena_truncate(mark) {
            return Err(self.warning(&e.message));
        }
        Ok(verdict)
    }

    /// Whether member `m`'s withdrawal is a plain straight one: no joint motion, no snap
    /// partners or presses, no lock, nothing unbuilt ([`Self::groups`]' members, the carry's).
    fn plain(&self, m: usize) -> bool {
        matches!(self.geom.motions.get(m), Some(JointMotion::Straight))
            && self.geom.extra.get(m).is_some_and(|extra| {
                !(extra.unbuilt
                    || extra.carved_self.is_some()
                    || !extra.partners.is_empty()
                    || !extra.press.is_empty()
                    || !extra.locked_by.is_empty())
            })
    }

    /// The fastened groups of [`Self::withdraw_groups`] in `present`, each ascending, in
    /// the order of their first member.
    fn groups(&self, present: &[bool]) -> Vec<Vec<usize>> {
        let n = present.len();
        let mut root: Vec<usize> = (0..n).collect();
        fn find(p: &mut [usize], mut x: usize) -> usize {
            while p[x] != x {
                p[x] = p[p[x]];
                x = p[x];
            }
            x
        }
        for e in &self.geom.graph.edges {
            if e.a < n && e.b < n && self.geom.fastened(e, present) {
                let (ra, rb) = (find(&mut root, e.a), find(&mut root, e.b));
                if ra != rb {
                    root[ra.max(rb)] = ra.min(rb);
                }
            }
        }
        let mut components: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        // (What is aboard a part goes along with it.)
        for m in (0..n).filter(|&m| present[m] && !self.geom.aboard.goes_along(m)) {
            let r = find(&mut root, m);
            components.entry(r).or_default().push(m);
        }
        let plain = |m: usize| {
            matches!(self.geom.motions.get(m), Some(JointMotion::Straight))
                && self.geom.extra.get(m).is_some_and(|extra| {
                    !(extra.unbuilt
                        || extra.carved_self.is_some()
                        || !extra.partners.is_empty()
                        || !extra.press.is_empty()
                        || !extra.locked_by.is_empty())
                })
        };
        components
            .into_values()
            .filter(|group| {
                group.len() >= 2
                    && group.iter().all(|&m| {
                        !self.fixed[m]
                            && !self.scene.is_spring_seat(m)
                            && plain(m)
                            && !self.geom.aboard.turns(m, present)
                    })
            })
            .collect()
    }

    /// Whether `group` is put together on its own before it goes in: several parts, or one with
    /// hardware of its own (the nut of a `reference(…)` in it, which is not mounted).
    fn pre_assembled(&self, group: &[usize], present: &[bool]) -> bool {
        let unit = self.geom.with_hardware(group, present).into_iter();
        let pieces = unit.filter(|&x| !self.geom.aboard.goes_along(x));
        pieces.count() > 1
    }

    /// A subassembly's own mounting order: the search on `group` alone with its base
    /// ([`group_base`]) fixed and the hardware between its members in `present`, or `None` when
    /// the group cannot be put together on its own. Each group is searched once.
    fn subassembly(
        &mut self,
        backend: &mut impl GeometryBackend,
        group: &[usize],
        present: &[bool],
    ) -> Result<Option<Withdrawn>, crate::diag::Diagnostic> {
        let alone = self.unit(group, present);
        if let Some(known) = self.sub_orders.get(&alone) {
            return Ok(known.clone());
        }
        let base = group_base(self.geom, group);
        let was_fixed = std::mem::replace(&mut self.fixed[base], true);
        let stall = self.deepest_stall.take();
        self.sub_base = Some(base);
        let mark = self.steps.len();
        std::mem::swap(&mut self.rigid_budget, &mut self.bench_budget);
        let result = self.withdraw(backend, alone.clone());
        std::mem::swap(&mut self.rigid_budget, &mut self.bench_budget);
        self.sub_base = None;
        self.fixed[base] = was_fixed;
        self.deepest_stall = stall;
        let inner = match result {
            Ok(()) => Some(Withdrawn {
                steps: self.steps.drain(mark..).collect(),
                last_hardware: std::mem::take(&mut self.last_hardware),
            }),
            Err(d) if self.exhausted => return Err(d),
            Err(_) => None,
        };
        self.sub_orders.insert(alone, inner.clone());
        Ok(inner)
    }

    /// The obstacle named for member `m` judged `rigid` along slot `k` (its own row judged
    /// `row`, the references removed from `statics`): the first present member whose pair
    /// the reference scan's memo ([`member_from_pairs`]) holds at `rigid`. A row judged
    /// `Indeterminate` was scanned in full, so that memo holds every present pair's verdict,
    /// as `rigid_pairs` does ([`LocatedGeom::row_verdict`] judges them all). A failing row's
    /// memo holds at `Fail` the first failing present pair of each failing judgement that
    /// met none held already — replayed here from the recorded judgements ([`RowHistory`]),
    /// judging the pairs that takes ([`LocatedGeom::first_fail`]). A row that passes while
    /// a reference fails holds no present `Fail`.
    fn obstacle(
        &mut self,
        backend: &mut impl GeometryBackend,
        (k, m): (usize, usize),
        statics: &[bool],
        rigid: Status,
        row: Status,
    ) -> Result<Option<usize>, crate::diag::Diagnostic> {
        let others = |o: &usize| *o != m && statics[*o];
        if rigid == Status::Indeterminate {
            return Ok((0..statics.len())
                .filter(others)
                .find(|&o| self.rigid_pairs[k].get(m, o) == Some(Status::Indeterminate)));
        }
        if rigid != Status::Fail || row != Status::Fail {
            return Ok(None);
        }
        let geom = self.geom;
        let mv = *self.movers[m].get_or_insert_with(|| geom.mover(backend, m));
        let mark = backend.arena_mark();
        let screws = &self.screws[m];
        let obstacle = geom.replayed_obstacle(
            backend,
            &mut self.rigid_pairs[k],
            self.rows.entry((k, m)).or_default(),
            m,
            statics,
            &|o| geom.mover_specs(&mv, m, k, o, screws),
        );
        if let Err(e) = backend.arena_truncate(mark) {
            return Err(self.warning(&e.message));
        }
        Ok(obstacle)
    }

    fn member(&self, m: usize) -> String {
        match self.geom.item(m) {
            Some(item) => format!("`{}`", item.name),
            None => format!("`{}` (member #{m})", self.names[m]),
        }
    }

    /// The bodies of the unit `members` in the state `present`: they and the hardware between
    /// them.
    fn unit(&self, members: &[usize], present: &[bool]) -> Vec<bool> {
        let mut inside = vec![false; present.len()];
        for m in self.geom.with_hardware(members, present) {
            inside[m] = true;
        }
        inside
    }

    /// The first of hardware `h`'s ways out of the state `present` that is clear of what is
    /// in and of the springs that stand (only straight off along its axis past those: the
    /// bound of its way is a cylinder on it). `Err`: a spring in its way.
    fn hardware_way(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        h: usize,
    ) -> Result<Option<usize>, crate::diag::Diagnostic> {
        let geom = self.geom;
        let springs = self.scene.standing_springs(present);
        let there = &geom.with_own_reference(h, present);
        let mv = *self.movers[h].get_or_insert_with(|| geom.mover(backend, h));
        for (k, way) in geom.cands[h].iter().enumerate() {
            let aside = geom.item(h).is_none_or(|i| !i.goes_off_along(way));
            if aside && !springs.is_empty() || geom.on_its_thread(h, k, there) {
                continue;
            }
            let mark = backend.arena_mark();
            let row = geom.row_verdict(
                backend,
                &mut self.rigid_pairs[k],
                h,
                there,
                Status::Pass,
                &|o| geom.pair_specs(&mv, h, k, o),
            );
            let past_springs = if row == Status::Pass && !springs.is_empty() {
                let key = (h, springs.clone());
                match self.hardware_past_springs.get(&key) {
                    Some(known) => known.clone(),
                    None => {
                        let index = h - geom.graph.parts.len();
                        let found = self.scene.hardware_way_in(backend, present, index);
                        self.hardware_past_springs.insert(key, found.clone());
                        found
                    }
                }
            } else {
                Ok(())
            };
            if let Err(e) = backend.arena_truncate(mark) {
                return Err(self.warning(&e.message));
            }
            past_springs?;
            if row == Status::Pass {
                return Ok(Some(k));
            }
        }
        Ok(None)
    }

    /// Take what holds `group` to anything else out of the state `present`
    /// ([`LocatedGeom::holding`]), before it leaves as one. `None`: some of it stays.
    fn loosen(
        &mut self,
        backend: &mut impl GeometryBackend,
        group: &[usize],
        present: &[bool],
    ) -> Option<hardware::Unfastened> {
        let held = self.geom.holding(group, present);
        hardware::take_off(held, present, &mut |h, state| {
            self.hardware_way(backend, state, h).ok().flatten()
        })
    }

    /// Take the hardware of member `m` out of the state `present` ([`LocatedGeom::unfasten`]):
    /// the pieces with their ways, and the state without them. `Err`: some of it keeps `m` in,
    /// and whether that is for a spring.
    fn unfasten(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        m: usize,
    ) -> Result<hardware::Unfastened, (crate::diag::Diagnostic, bool)> {
        let geom = self.geom;
        let mut ways = BTreeMap::new();
        let mut spring = None;
        let out = geom.unfasten(m, present, &mut |h, state| match self
            .hardware_way(backend, state, h)
        {
            Ok(Some(k)) => {
                ways.insert(h, k);
                Status::Pass
            }
            Ok(None) => Status::Fail,
            Err(d) => {
                spring.get_or_insert(d);
                Status::Indeterminate
            }
        });
        if out.status != Status::Pass {
            let kept = geom
                .fittings(m, &out.left)
                .last()
                .map(|&h| self.member(h))
                .unwrap_or_default();
            return Err(match spring {
                Some(d) => (d, true),
                None => {
                    let why = format!(
                        "{kept} has no way in to {} past what is there",
                        self.member(m)
                    );
                    (self.warning(&why), false)
                }
            });
        }
        let first = out.first.iter().map(|h| (*h, ways[h])).collect();
        Ok((first, out.left))
    }

    /// The hardware that alone keeps `m` from leaving `present` along its way `k`, taken out:
    /// `None` when there is none, or some of it cannot leave.
    fn hardware_out_of(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        m: usize,
        k: usize,
    ) -> Result<Option<Vec<(usize, usize)>>, crate::diag::Diagnostic> {
        let geom = self.geom;
        let mv = *self.movers[m].get_or_insert_with(|| geom.mover(backend, m));
        let mut left = present.to_vec();
        let mut waiting = Vec::new();
        for h in geom.hardware().filter(|&h| present[h]) {
            let mut alone = vec![false; present.len()];
            alone[h] = true;
            let mark = backend.arena_mark();
            let row = geom.row_verdict(
                backend,
                &mut self.rigid_pairs[k],
                m,
                &alone,
                Status::Pass,
                &|o| geom.mover_specs(&mv, m, k, o, &self.screws[m]),
            );
            if let Err(e) = backend.arena_truncate(mark) {
                return Err(self.warning(&e.message));
            }
            for &r in &self.attached[m] {
                alone[r] = present[r];
            }
            let load = geom.status_of_the_load(backend, &mut self.rigid_pairs[k], (m, k), &alone);
            if worst(row, load) != Status::Pass {
                waiting.push(h);
            }
        }
        let mut out = Vec::new();
        while !waiting.is_empty() {
            let mut next = None;
            for (at, &h) in waiting.iter().enumerate() {
                if let Ok(Some(way)) = self.hardware_way(backend, &left, h) {
                    next = Some((at, h, way));
                    break;
                }
            }
            let Some((at, h, way)) = next else {
                return Ok(None);
            };
            waiting.remove(at);
            left[h] = false;
            out.push((h, way));
        }
        Ok((!out.is_empty()).then_some(out))
    }

    /// The panel nuts whose part is out of `present` follow it where they can.
    fn follow_loose_nuts(
        &mut self,
        backend: &mut impl GeometryBackend,
        present: &mut [bool],
    ) -> Result<Vec<(usize, usize)>, crate::diag::Diagnostic> {
        let mut out = Vec::new();
        for h in self.geom.hardware() {
            if present[h] && self.geom.loose(h, present) {
                if let Ok(Some(way)) = self.hardware_way(backend, present, h) {
                    present[h] = false;
                    out.push((h, way));
                }
            }
        }
        Ok(out)
    }

    /// Every part that comes out is out: so must the hardware be that is left
    /// ([`Withdrawn::last_hardware`]).
    fn withdraw_last_hardware(
        &mut self,
        backend: &mut impl GeometryBackend,
        mut present: Vec<bool>,
    ) -> Result<(), crate::diag::Diagnostic> {
        let mut out = Vec::new();
        loop {
            let waiting: Vec<usize> = self.geom.hardware().filter(|&h| present[h]).collect();
            let Some(&first) = waiting.first() else { break };
            let mut next = None;
            for h in waiting {
                if let Some(way) = self.hardware_way(backend, &present, h)? {
                    next = Some((h, way));
                    break;
                }
            }
            let Some((h, way)) = next else {
                return Err(self.warning(&format!(
                    "{} has no way in past what is there",
                    self.member(first)
                )));
            };
            present[h] = false;
            out.push((h, way));
        }
        self.last_hardware = out;
        Ok(())
    }

    fn warning(&self, why: &str) -> crate::diag::Diagnostic {
        self.scene
            .unresolved(why)
            .unwrap_or_else(|| crate::diag::Diagnostic::warning(why, self.span).with_code("W0832"))
    }
}

/// The arc (mm) a keyed joint's assembly turn may move its outermost point between two
/// samples of the turn sweep — below the thinnest printable wall, so a lip cannot tunnel.
pub const JOINT_TWIST_SAFE_STEP_MM: f64 = 0.4;

/// How a member is withdrawn through its parent connector when that is a retained joint.
#[derive(Clone, Debug)]
enum JointMotion {
    /// Not a joint (or no joint motion): the plain straight withdrawal.
    Straight,
    /// A keyed joint: turn by `angle` about `axis` through `loc` (to the assembly pose),
    /// then withdraw straight.
    Keyed {
        axis: [f64; 3],
        loc: [f64; 3],
        angle: f64,
    },
    /// A snap joint: straight, with the receiver's CERTIFIED interference region carved
    /// out — of the partner (`carved_partner`, the member is the mover) or of the member
    /// itself (`carved_self`, the member is the receiver). Both `None`: the region could
    /// not be built (indeterminate, never a bypass).
    Snap {
        partner: usize,
        carved_partner: Option<Handle>,
        carved_self: Option<Handle>,
    },
}

/// The OTHER snap joints one member passes through on its straight withdrawal (see
/// [`extra_snaps`]).
#[derive(Clone, Debug, Default)]
struct ExtraSnaps {
    /// `(partner, the partner with its receiver's certified region carved out, its box)`
    /// — the member is the mover of those joints.
    partners: Vec<(usize, Handle, Option<BBox>)>,
    /// The member itself with every such region of a joint it RECEIVES carved out.
    carved_self: Option<Handle>,
    /// A qualifying joint whose region could not be built (never a bypass).
    unbuilt: bool,
    /// Every snap joint this withdrawal passes (the parent's included): `(partner, its
    /// insertion-force upper bound — None when no material is known —, its \`max_insert\`)`.
    press: Vec<(usize, Option<f64>, f64)>,
    /// W5c: the LOCK collars that block this member's withdrawal while they are present
    /// (locked): the member's snap cannot open until its collar is slid down.
    locked_by: Vec<usize>,
}

impl ExtraSnaps {
    /// The press with the members `present`: the snaps whose partner is there are pressed
    /// TOGETHER, so their insertion forces add up against the smallest limit (a single
    /// joint is the joint proof's). `Fail` over the limit (the member cannot be inserted
    /// this way — a blocked withdrawal, like a collision), `Indeterminate` when a force of
    /// a simultaneous press is unknown, else `Pass`.
    /// `≤ F N through k snap joints at once, over the L N limit` when the press with
    /// `present` is over its limit.
    fn press_detail(&self, present: &[bool]) -> Option<String> {
        if self.press_status(present) != Status::Fail {
            return None;
        }
        if let Some(l) = self
            .locked_by
            .iter()
            .find(|l| present.get(**l).copied().unwrap_or(false))
        {
            return Some(format!("is held by the locked collar #{l} of its joint"));
        }
        let now: Vec<&(usize, Option<f64>, f64)> = self
            .press
            .iter()
            .filter(|(p, _, _)| present.get(*p).copied().unwrap_or(false))
            .collect();
        let sum: f64 = now.iter().filter_map(|x| x.1).sum();
        let lim = now.iter().map(|x| x.2).fold(f64::INFINITY, f64::min);
        Some(format!(
            "needs {} N through {} snap joints at once, over the {} N limit",
            crate::joint::num(sum),
            now.len(),
            crate::joint::num(lim)
        ))
    }

    fn press_status(&self, present: &[bool]) -> Status {
        if self
            .locked_by
            .iter()
            .any(|l| present.get(*l).copied().unwrap_or(false))
        {
            return Status::Fail;
        }
        let now: Vec<&(usize, Option<f64>, f64)> = self
            .press
            .iter()
            .filter(|(p, _, _)| present.get(*p).copied().unwrap_or(false))
            .collect();
        if now.len() < 2 {
            return Status::Pass;
        }
        let mut sum = 0.0;
        let mut lim = f64::INFINITY;
        for (_, f, l) in now {
            let Some(f) = f else {
                return Status::Indeterminate;
            };
            sum += f;
            lim = lim.min(*l);
        }
        if sum <= lim {
            Status::Pass
        } else {
            Status::Fail
        }
    }

    /// The carved static (and its trusted box) standing in for partner `o`, if any.
    fn partner(&self, o: usize) -> Option<(Handle, Option<BBox>)> {
        self.partners
            .iter()
            .find(|(p, _, _)| *p == o)
            .map(|&(_, c, b)| (c, b))
    }
}

/// W6b — every snap joint a member passes through on its straight withdrawal BESIDES its
/// parent joint ([`joint_motions`]): a closed chain's link (a ride) sits in two snap
/// joints, and the link that closes the loop snaps both at once. For member `m`
/// withdrawn along `axes[m]`, each certified snap joint to another member whose OPENING
/// axis is that direction (the mover pulled out along the joint's `+Z`, the receiver
/// along `−Z`) passes through its receiver's CERTIFIED interference region exactly like
/// the parent joint (OV3); every other overlap or obstacle still collides. A member with
/// no such joint gets nothing (the historical behaviour).
#[allow(clippy::too_many_arguments)]
fn extra_snaps(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    parents: &[Option<usize>],
    axes: &[[f64; 3]],
    handles: &[Handle],
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
    skip: &[bool],
) -> Vec<ExtraSnaps> {
    let n = graph.parts.len();
    let mut out = vec![ExtraSnaps::default(); n];
    if design.joints.is_empty() {
        return out;
    }
    let resolver = design.manufacturing_resolver();
    // The insertion-force upper bound (N) of one snap joint at its parts' resolved
    // tolerances (the receiver's material, else the one it was sized for); `None` when
    // no material is known.
    let force_of = |spec: &crate::joint::JointSpec, recv: usize, mover: usize| -> Option<f64> {
        let tol = |member: usize| {
            graph
                .parts
                .get(member)
                .and_then(|p| resolver.part(p.shape).fdm)
                .map(|s| crate::joint::size_tolerance(&s))
                .unwrap_or_else(|| crate::joint::size_tolerance(&spec.sizing))
        };
        let mat = graph
            .parts
            .get(recv)
            .and_then(|p| resolver.part(p.shape).material)
            .or(spec.sized_for)?;
        let e = mat.mechanical.youngs_modulus.value;
        Some(crate::joint::snap_force_numbers(spec, tol(mover), tol(recv), e).insertion)
    };
    for (m, extra) in out.iter_mut().enumerate().skip(1) {
        if skip.get(m).copied().unwrap_or(false) {
            continue;
        }
        let parent = parents.get(m).copied().flatten();
        let d = axes[m];
        // The press: every snap joint this withdrawal passes (the parent's included).
        if let Some(pe) = parent.and_then(|e| graph.edges.get(e)) {
            let spec = design
                .connectors
                .get(pe.connector)
                .and_then(|c| c.kind.joint())
                .and_then(|k| design.joints.get(k));
            if let Some(spec) = spec.filter(|s| s.style.is_snap()) {
                if !uncertified.contains(&pe.connector) {
                    let partner = if pe.a == m { pe.b } else { pe.a };
                    extra
                        .press
                        .push((partner, force_of(spec, pe.a, pe.b), spec.max_insert));
                }
            }
        }
        for (ei, edge) in graph.edges.iter().enumerate() {
            if Some(ei) == parent || (edge.a != m && edge.b != m) {
                continue;
            }
            let Some(conn) = design.connectors.get(edge.connector) else {
                continue;
            };
            let Some(spec) = conn.kind.joint().and_then(|k| design.joints.get(k)) else {
                continue;
            };
            if !spec.style.is_snap() || uncertified.contains(&edge.connector) {
                continue;
            }
            // `edge.a` owns the connector's first (receiver) interface.
            let (recv, mover) = (edge.a, edge.b);
            let Some(w) =
                crate::assembly::world_interface_frame(design, graph, solved, conn.a, recv)
            else {
                continue;
            };
            let z = w.z_axis();
            let along = d[0] * z[0] + d[1] * z[1] + d[2] * z[2];
            let qualifies =
                (m == mover && along >= 1.0 - 1e-9) || (m == recv && along <= -(1.0 - 1e-9));
            if !qualifies {
                continue;
            }
            let tol = |member: usize| {
                graph
                    .parts
                    .get(member)
                    .and_then(|p| resolver.part(p.shape).fdm)
                    .map(|s| crate::joint::size_tolerance(&s))
                    .unwrap_or_else(|| crate::joint::size_tolerance(&spec.sizing))
            };
            let deflection = crate::joint::snap_deflection(spec, tol(mover), tol(recv));
            let partner = if m == mover { recv } else { mover };
            extra
                .press
                .push((partner, force_of(spec, recv, mover), spec.max_insert));
            let Some(region) = crate::joint::certified_region(spec, deflection, &w, backend) else {
                extra.unbuilt = true;
                continue;
            };
            if m == mover {
                match backend.cut(handles[recv], region) {
                    Ok(c) => {
                        let b = member_box(backend, c);
                        extra.partners.push((recv, c, b));
                    }
                    Err(_) => extra.unbuilt = true,
                }
            } else {
                let base = extra.carved_self.unwrap_or(handles[m]);
                match backend.cut(base, region) {
                    Ok(c) => extra.carved_self = Some(c),
                    Err(_) => extra.unbuilt = true,
                }
            }
        }
    }
    out
}

/// The joint motion of every member (index-aligned with the graph's parts).
#[allow(clippy::too_many_arguments)]
fn joint_motions(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    parents: &[Option<usize>],
    handles: &[Handle],
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
    skip: &[bool],
) -> Vec<JointMotion> {
    let n = graph.parts.len();
    let mut out = vec![JointMotion::Straight; n];
    if design.joints.is_empty() {
        return out;
    }
    let resolver = design.manufacturing_resolver();
    for (m, motion) in out.iter_mut().enumerate().skip(1) {
        if skip.get(m).copied().unwrap_or(false) {
            continue;
        }
        let Some(edge) = parents
            .get(m)
            .copied()
            .flatten()
            .and_then(|e| graph.edges.get(e))
        else {
            continue;
        };
        let Some(conn) = design.connectors.get(edge.connector) else {
            continue;
        };
        let Some(spec) = conn.kind.joint().and_then(|k| design.joints.get(k)) else {
            continue;
        };
        // An ALTERED joint (its features are not the builder's) has no certified
        // assembly motion: its partner moves straight and every overlap collides.
        if uncertified.contains(&edge.connector) {
            continue;
        }
        // The receiver is the member owning the connector's first interface.
        let recv = if crate::assembly::interface_owner(design, conn.a) == Some(edge.b) {
            edge.b
        } else {
            edge.a
        };
        let partner = if edge.a == m { edge.b } else { edge.a };
        let Some(w) = crate::assembly::world_interface_frame(design, graph, solved, conn.a, recv)
        else {
            continue;
        };
        let sign = if m == recv { -1.0 } else { 1.0 };
        match spec.style {
            crate::joint::JointStyle::Keyed => {
                let (axis, angle) = match spec.kind {
                    crate::joint::JointKind::Ball | crate::joint::JointKind::Tongue => {
                        (w.z_axis(), std::f64::consts::FRAC_PI_2)
                    }
                    crate::joint::JointKind::Hinge => (
                        [w.rot[0][0], w.rot[1][0], w.rot[2][0]],
                        crate::joint::keyed_hinge_assembly_angle(spec),
                    ),
                };
                *motion = JointMotion::Keyed {
                    axis,
                    loc: w.trans,
                    angle: sign * angle,
                };
            }
            crate::joint::JointStyle::Snap { .. } => {
                let tol = |member: usize| {
                    graph
                        .parts
                        .get(member)
                        .and_then(|p| resolver.part(p.shape).fdm)
                        .map(|s| crate::joint::size_tolerance(&s))
                        .unwrap_or_else(|| crate::joint::size_tolerance(&spec.sizing))
                };
                let mover = if recv == edge.a { edge.b } else { edge.a };
                let deflection = crate::joint::snap_deflection(spec, tol(mover), tol(recv));
                let carved = crate::joint::certified_region(spec, deflection, &w, backend)
                    .and_then(|region| backend.cut(handles[recv], region).ok());
                *motion = if m == recv {
                    JointMotion::Snap {
                        partner,
                        carved_partner: None,
                        carved_self: carved,
                    }
                } else {
                    JointMotion::Snap {
                        partner,
                        carved_partner: carved,
                        carved_self: None,
                    }
                };
            }
        }
    }
    out
}

/// Decide whether `candidate` can be inserted (along `+Z`, from the retracted start
/// down to its seat) given the already-`placed` members — on the [`Status`] lattice:
///
///  - `Pass`          — every sample against every placed part is confidently clear;
///  - `Fail`          — some sample confidently collides with a placed part (BLOCKED);
///  - `Indeterminate` — no confident collision, but some sample could not be measured.
///
/// A part directly COAXIALLY mated to an already-placed part overlaps it at the SEAT
/// by design (shaft-in-bore); that overlap is excused ONLY at the seated sample. At
/// every retracted sample the coaxial mate is still tested, so a part too wide to
/// pass the bore mouth is caught. The candidate's own seated handle is translated
/// `+Z` by each sample offset; a non-finite offset is rejected before the kernel.
fn insertion_status(
    design: &Design,
    graph: &AssemblyGraph,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
    candidate: usize,
    placed: &[bool],
    sweep: Sweep,
) -> Status {
    // The candidate's seated geometry handle. If it did not lower to a measurable
    // handle, we cannot prove its insertion clear => indeterminate (never a pass).
    let Some(cand_shape) = graph.parts.get(candidate).map(|p| p.shape) else {
        return Status::Indeterminate;
    };
    let Some(cand_handle) = placement_of(placements, cand_shape) else {
        return Status::Indeterminate;
    };

    // The already-placed parts to test against, in ascending member order, each
    // flagged whether it is a COAXIAL SEAT mate of the candidate. For a coaxial mate
    // the solids overlap AT THE SEAT by design (shaft-in-bore), so that overlap is not
    // a collision — but ONLY at the seated sample. We still sweep the RETRACTED
    // approach against it, so a part too WIDE to pass the bore mouth (its envelope
    // fouls the mate before it reaches the seat) is correctly caught instead of being
    // waved through by a blanket exclusion (Review 2 HIGH). A placed part that did NOT
    // lower to a measurable handle cannot be RULED OUT as a blocker, so it taints the
    // candidate as indeterminate (never a silent pass).
    let mut handles: Vec<Handle> = Vec::new();
    let mut seat_excused: Vec<bool> = Vec::new();
    let mut saw_indeterminate = false;
    for (other, &is_placed) in placed.iter().enumerate() {
        if !is_placed || other == candidate {
            continue;
        }
        let is_seat = coaxially_mated(design, graph, candidate, other);
        let other_shape = graph.parts[other].shape;
        match placement_of(placements, other_shape) {
            Some(h) => {
                handles.push(h);
                seat_excused.push(is_seat);
            }
            // Cannot resolve this placed part's geometry: we cannot prove the
            // candidate clear of it, so the insertion is at best indeterminate.
            None => saw_indeterminate = true,
        }
    }
    if handles.is_empty() {
        // Nothing measurable to collide with. If every placed part resolved (none
        // tainted us indeterminate), the insertion is genuinely clear — the "first
        // part onto a bare ground" / single-part case, the boundary the conservative
        // model gets right (emptiness of the scan is the proof). Otherwise an
        // unresolved placed part leaves it indeterminate.
        return if saw_indeterminate {
            Status::Indeterminate
        } else {
            Status::Pass
        };
    }

    // Sweep the candidate's seated handle along the assembly insertion axis (+Z — the
    // only axis the connector solver emits today, so the current path is numerically
    // unchanged) from the retracted start down to the seat, measuring against every
    // placed target. The shared core handles the per-sample lattice; the seat sample
    // (offset == 0) excuses a coaxial mate's intended shaft-in-bore overlap.
    sweep_overlap_status(
        backend,
        cand_handle,
        [0.0, 0.0, 1.0],
        sweep.retraction,
        sweep.samples,
        &handles,
        &seat_excused,
        saw_indeterminate,
        // The declared insertion-order path tolerates an intended press-fit seat.
        PRESS_FIT_ALLOWANCE,
    )
}

/// The SHARED per-sample sweep core behind both [`insertion_status`] and
/// [`straight_path_is_clear`]: translate `moving` along the unit `axis` from `offset
/// = retraction` (the retracted start) down to `offset = 0` (the seat) at `samples`
/// linearly-spaced positions, and at each sample measure
/// [`GeometryBackend::common_volume`] against every static in `statics`, deciding the
/// overlap on the [`Status`] lattice.
///
///  - any sample/static pair that confidently `Fail`s ⇒ the whole sweep is `Fail`
///    (a confident collision) and we return immediately;
///  - a near-boundary measurement, a backend error, or a non-finite offset taints the
///    sweep `Indeterminate` (an unmeasured sample is NEVER treated as clear — the
///    no-kernel stub yields `Indeterminate`, never a silent `Pass`);
///  - only a sweep with EVERY sample against EVERY static a confident `Pass` is `Pass`.
///
/// `seat_excused[i]` excuses static `i` AT THE SEAT sample (`offset == 0`) only — the
/// intended coaxial shaft-in-bore overlap the assembly-graph path must not count as a
/// collision. Pass an all-`false` slice (or an empty one) for a path-clearance sweep
/// where the moving body must clear every static at EVERY sample including the seat.
/// `statics` and `seat_excused` are indexed in lock-step; a shorter `seat_excused`
/// treats the missing tail as not excused. `seed_indeterminate` carries in a taint
/// already observed by the caller (e.g. an unresolved placed handle).
///
/// Deterministic: a fixed retracted-to-seat sample order, every iteration a `Vec`.
#[allow(clippy::too_many_arguments)]
fn sweep_overlap_status(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    axis: [f64; 3],
    retraction: f64,
    samples: usize,
    statics: &[Handle],
    seat_excused: &[bool],
    seed_indeterminate: bool,
    allowance: f64,
) -> Status {
    let mut saw_indeterminate = seed_indeterminate;
    for s in 0..samples {
        let offset = sample_offset(retraction, samples, s);
        if !offset.is_finite() {
            // Defense in depth: a non-finite offset must never reach the kernel.
            saw_indeterminate = true;
            continue;
        }
        // The moving body retracted to this sample: its seated handle translated along
        // `axis` by `offset` (for the +Z path this is exactly `(0, 0, offset)`).
        let moved = match translate_sample(backend, moving, axis, offset) {
            Ok(h) => h,
            Err(_) => {
                // Could not build the retracted geometry: this sample is unmeasured.
                saw_indeterminate = true;
                continue;
            }
        };
        // The SEATED sample is the last one (offset == 0): there a coaxial mate's
        // overlap is the intended seat, not a collision, so it is excused. At every
        // RETRACTED sample (offset > 0) even a coaxial mate must be clear — a part too
        // wide to enter the bore fouls the mate on the way in and is BLOCKED.
        let at_seat = offset == 0.0;
        for (i, &other_handle) in statics.iter().enumerate() {
            if at_seat && seat_excused.get(i).copied().unwrap_or(false) {
                // The intended shaft-in-bore overlap at the seat: not a collision.
                continue;
            }
            match backend.common_volume(moved, other_handle) {
                Ok(v) => match decide_overlap(v, allowance) {
                    Status::Fail => return Status::Fail, // a confident collision: BLOCKED
                    Status::Indeterminate => saw_indeterminate = true,
                    Status::Pass => { /* clear at this sample */ }
                },
                Err(_) => saw_indeterminate = true,
            }
        }
    }

    if saw_indeterminate {
        Status::Indeterminate
    } else {
        Status::Pass
    }
}

/// SWEEP a moving solid along a straight axis and report whether it stays CLEAR of a
/// set of static solids at EVERY sample, INCLUDING the seat — the kernel-level
/// path-clearance primitive M2's insertion-channel feature carves a clearance volume
/// from, with NO assembly graph.
///
/// `moving_seated` is the moving body in its SEATED (`offset == 0`) pose; `statics`
/// are the bodies it must not foul; `axis` is the unit insertion–withdrawal direction;
/// `retraction` is how far back along `axis` (mm) the sweep starts. The body is sampled
/// from `offset = retraction` (the retracted start) down to `offset = 0` (the seat) at
/// [`sample_count`]`(retraction)` linearly-spaced positions — the same bounded-step
/// sweep [`solve_order`] uses, so a non-prismatic obstruction between two coarse
/// samples is not stepped over.
///
/// Returns, on the [`Status`] lattice:
///
///  - `Fail`          — some sample confidently collides with some static (a real foul);
///  - `Pass`          — EVERY sample against EVERY static is a confident clear, seat
///    included (there is NO coaxial-seat exclusion here: a channel's carved body must
///    clear the insert at the seat too);
///  - `Indeterminate` — no confident collision, but some sample could not be confidently
///    measured (a near-boundary value, or a BACKEND ERROR — the dependency-free
///    [`crate::geom::StubBackend`] has no kernel). An unmeasured sample is NEVER treated
///    as clear, so the stub yields `Indeterminate`, never a silent `Pass`.
///
/// `axis` is assumed UNIT length (the caller derives it from a face normal — see
/// [`align_z_to`]); a zero/degenerate axis simply produces a no-op translate per sample
/// and is the caller's responsibility to avoid. Deterministic: a fixed sample order,
/// every iteration a `Vec`.
pub fn straight_path_is_clear(
    backend: &mut impl GeometryBackend,
    moving_seated: Handle,
    statics: &[Handle],
    axis: [f64; 3],
    retraction: f64,
) -> Status {
    if statics.is_empty() {
        // Nothing to collide with: the sweep is trivially clear (emptiness of the scan
        // is the proof, mirroring `insertion_status`'s bare-ground boundary).
        return Status::Pass;
    }
    let samples = sample_count(retraction);
    // No coaxial-seat exclusion for a channel: the carved body must clear EVERY static
    // at EVERY sample including the seat, so every static is non-excused. The declared
    // insertion-channel path keeps the press-fit allowance (unchanged behavior).
    sweep_overlap_status(
        backend,
        moving_seated,
        axis,
        retraction,
        samples,
        statics,
        &[],
        false,
        PRESS_FIT_ALLOWANCE,
    )
}

/// A hard-capped CONSERVATIVE sample count for a `travel`-mm sweep whose inter-sample
/// step must not exceed the caller's MEASURED `safe_step` (mm) — the assembly-motion M2
/// straight-separation test bounds its step by measured geometry, NOT the flat
/// [`MAX_SAMPLE_STEP_MM`]. Returns:
///
///  - `None` if `safe_step` is not a usable positive finite length (no safe step can be
///    established), OR if honoring it over `travel` would need MORE than [`MAX_SAMPLES`]
///    samples (the step cannot be honored within the bounded, fuel-limited cap). The
///    caller routes `None` to `Indeterminate` — NEVER a coarser silent `Pass` that could
///    tunnel a thin trapping feature between two samples.
///  - `Some(n)` otherwise, with `n >= `[`INSERTION_SAMPLES`] (never coarser than the base
///    sweep) and the inter-sample step `<= safe_step`.
///
/// Deterministic in `(travel, safe_step)`; pure arithmetic, no kernel.
pub fn conservative_sample_count(travel: f64, safe_step: f64) -> Option<usize> {
    if !(safe_step.is_finite() && safe_step > 0.0) {
        return None; // no safe step establishable
    }
    if !(travel.is_finite() && travel > 0.0) {
        // No travel to sweep: the base sample count is trivially safe.
        return Some(INSERTION_SAMPLES);
    }
    // Points needed so `travel / (n - 1) <= safe_step` ⇒ `n >= travel / safe_step + 1`.
    // `ceil` so the realized step never exceeds the bound.
    let needed_f = (travel / safe_step).ceil();
    // If honoring the step would exceed the hard cap, the safe step CANNOT be established
    // within the fuel-limited bound ⇒ `None` ⇒ Indeterminate at the caller. NEVER clamp
    // DOWN to a coarser sweep (that would silently reintroduce the tunnel blind spot).
    if !needed_f.is_finite() || needed_f + 1.0 > MAX_SAMPLES as f64 {
        return None;
    }
    // A finer count than the base minimum is always safe (only catches more overlap).
    Some((needed_f as usize + 1).max(INSERTION_SAMPLES))
}

/// CONSERVATIVE straight-separation clearance sweep — the assembly-motion **M2** primitive.
///
/// Like [`straight_path_is_clear`], sweeps `moving_seated` along the unit `axis` from the
/// retracted start (`offset = retraction`) down to the seat (`offset = 0`) and reports on
/// the [`Status`] lattice whether it stays CLEAR of every static in `statics`. The
/// DIFFERENCE — the codex soundness upgrade — is the sampling DENSITY: the inter-sample
/// step is bounded by the caller's MEASURED `safe_step` (mm), not the flat
/// [`MAX_SAMPLE_STEP_MM`], so a thin trapping feature (a bayonet lug, a flange) whose axial
/// extent is under the flat step cannot hide between two coarse samples. A `safe_step` that
/// cannot be established or honored within the bounded sample cap
/// ([`conservative_sample_count`] returns `None`) is `Indeterminate`, NEVER a coarser
/// silent `Pass`.
///
/// Every static is NON-EXCUSED — the moving body must clear at EVERY sample INCLUDING the
/// seat (this is a SEPARATION test, not the assembly-graph coaxial-seat sweep). A
/// near-boundary overlap (a near-CONTACT sample), a backend error, or the no-kernel stub
/// taints the sweep `Indeterminate`: an unmeasured / near-contact sample is NEVER treated
/// as clear.
///
/// `axis` is the sign-canonicalized extraction direction (static→moving); a straight pull
/// along it is exactly the reverse of the assembly insert. `retraction` must be large
/// enough that the retracted start is FULLY clear of every static (the caller's contract,
/// as with [`straight_path_is_clear`]).
///
/// A NEW entry point: the shipped [`straight_path_is_clear`] (the declared insertion-channel
/// path in `channel.rs`) is untouched. Deterministic: fixed sample order, every iteration a
/// `Vec`.
pub fn conservative_separation_status(
    backend: &mut impl GeometryBackend,
    moving_seated: Handle,
    statics: &[Handle],
    axis: [f64; 3],
    retraction: f64,
    safe_step: f64,
) -> Status {
    if statics.is_empty() {
        // Nothing to collide with: trivially clear (emptiness of the scan is the proof,
        // mirroring `straight_path_is_clear`'s bare-ground boundary).
        return Status::Pass;
    }
    let Some(samples) = conservative_sample_count(retraction, safe_step) else {
        // No safe sampling step could be established within the bounded cap: we cannot
        // PROVE the separation clear ⇒ Indeterminate, never a coarser Pass.
        return Status::Indeterminate;
    };
    // No coaxial-seat exclusion: a separation sweep's moving body must clear EVERY static
    // at EVERY sample including the seat. A SWEPT motion drives the body THROUGH the gap, so
    // it uses the STRICT motion allowance — never the seated press-fit tolerance (a 0.5 mm³
    // gouge mid-pull is a real foul, not a fit).
    sweep_overlap_status(
        backend,
        moving_seated,
        axis,
        retraction,
        samples,
        statics,
        &[],
        false,
        MOTION_CLEARANCE_ALLOWANCE,
    )
}

/// Certify a straight translation against a stationary solid. During an
/// interval the gap can shrink by at most the translation from its midpoint.
/// Supply conservative enclosing boxes for the two handles at the start.
pub fn continuous_translation_status(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    stationary: Handle,
    (moving_box, stationary_box): (BBox, BBox),
    axis: [f64; 3],
    travel: f64,
) -> Status {
    const CLEARANCE_MARGIN: f64 = 1e-6;
    if !travel.is_finite() || travel < 0.0 || axis.iter().any(|d| !d.is_finite()) {
        return Status::Indeterminate;
    }
    if trusted_box(&moving_box).is_none() || trusted_box(&stationary_box).is_none() {
        return Status::Indeterminate;
    }
    let speed = axis[0].hypot(axis[1]).hypot(axis[2]);
    let mut lo = 0.0_f64;
    let mut hi = travel;
    for (i, d) in axis.into_iter().enumerate() {
        let start = stationary_box.min[i] - moving_box.max[i] - CLEARANCE_MARGIN;
        let end = stationary_box.max[i] - moving_box.min[i] + CLEARANCE_MARGIN;
        if d == 0.0 {
            if start > 0.0 || end < 0.0 {
                return Status::Pass;
            }
        } else {
            let (a, b) = (start / d, end / d);
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
        }
    }
    if lo > hi {
        return Status::Pass;
    }

    let mut intervals = vec![(lo, hi)];
    let mut unresolved = false;
    for _ in 0..256 {
        let Some((lo, hi)) = intervals.pop() else {
            return if unresolved {
                Status::Indeterminate
            } else {
                Status::Pass
            };
        };
        let half = 0.5 * (hi - lo);
        let mid = lo + half;
        let mark = backend.arena_mark();
        let sample = (|| {
            let at = translate_sample(backend, moving, axis, mid).ok()?;
            let gap = backend.separation(at, stationary).ok()?;
            if gap.is_finite() && gap > half * speed + CLEARANCE_MARGIN {
                return Some(Status::Pass);
            }
            if gap == 0.0 {
                let v = backend.common_volume(at, stationary).ok()?;
                if v.is_finite() && v > CLEARANCE_MARGIN {
                    return Some(Status::Fail);
                }
            }
            Some(Status::Indeterminate)
        })();
        if backend.arena_truncate(mark).is_err() {
            return Status::Indeterminate;
        }
        match sample {
            Some(Status::Pass) => continue,
            Some(Status::Fail) => return Status::Fail,
            Some(Status::Indeterminate) if half * speed > CLEARANCE_MARGIN => {
                intervals.extend([(mid, hi), (lo, mid)]);
            }
            _ => unresolved = true,
        }
    }
    Status::Indeterminate
}

/// How many flush planes deep [`continuous_slide_status`] splits a sliding contact (a plate
/// on its ledges, then the same plate against a wall): never at a plane split at before.
const SLIDE_SPLIT_DEPTH: usize = 3;

/// The most poses one level of [`continuous_slide_status`] measures (its fuel: a pair it
/// cannot certify within them is `Indeterminate`).
const SLIDE_POSES: usize = MAX_SAMPLES;

/// The thinnest slab (mm, each side of a contact's plane) [`continuous_slide_status`] cuts
/// the bodies at: the kernel's confusion tolerance (a cut closer to a face is not a cut).
const SLIDE_SLAB_MIN_MM: f64 = 1e-7;

/// A gap (mm) at or below which two bodies TOUCH ([`continuous_slide_status`]).
const SLIDE_TOUCH_MM: f64 = 1e-6;

/// What one level of [`continuous_slide_status`] found along the travel.
enum Slide {
    /// Every pose apart.
    Clear,
    /// A measured pose overlaps above the allowance.
    Collide,
    /// Not certified (unmeasurable, or the pose budget spent).
    Open,
    /// A pose (its offset) where the bodies touch, within the allowance.
    Contact(f64),
}

/// CONTINUOUS clearance of `moving` (box `mbox`) translated `0..=travel` mm along the unit
/// `axis` past the still `stat` (box `sbox`), a SLIDING CONTACT allowed: no pose of the whole
/// travel — not just sampled ones — shares more than `allowance` mm³ with it. The sampled
/// sweeps of a member that moves together with others (a pre-assembled group,
/// [`SpringSearch::withdraw_groups`]) refine only their first step near the seat, so a thin
/// rib between two later samples passes them; this is its certificate.
///
/// Between measured poses the gap is the proof: a translation by `Δ` moves every point by
/// `|Δ|`, so an interval whose midpoint is apart by more than its half-length is clear, and
/// any other is halved ([`slide_level`]). A pose found TOUCHING (a plate riding on its
/// ledges) cannot be cleared that way, so the contact is SPLIT at the plane `n · x = c` the
/// two meet in ([`crate::collide::contact_plane`], `n` out of `stat`), along which `moving`
/// slides or leaves it (it may move INTO it by at most `δ = max(0, −n · axis) · travel`):
/// every common point then lies in `stat`'s part beyond `c + ε` (`S⁺`), in `moving`'s part
/// before `c − ε` (`M⁻`, carried along), or in the slab between — which holds at most
/// `(2ε + δ) · A` mm³ of `moving` (`A` its box's shadow on the plane, `δ ≤ ε`; a body leaving
/// the plane only narrows its slab). Every slab of the split tree is charged to ONE budget,
/// the allowance: `ε` is an eighth of it spread over `3·A` (so up to seven splits fit), but
/// never thinner than [`SLIDE_SLAB_MIN_MM`] — a body too large for that (a 700 mm plate)
/// takes the thinnest slab and is split while its slab still fits what is left. So the pair
/// is clear when `moving` is clear of `S⁺` and `M⁻` of `stat`, each certified the same way (a
/// contact there is split again at a new plane, at most [`SLIDE_SPLIT_DEPTH`] deep), and at
/// every pose the common volume is at most the slabs charged. A measured pose
/// overlapping above the allowance fails it; anything not certified — a contact in no plane
/// along the axis, a pose the kernel cannot measure, the pose budget spent — is
/// `Indeterminate`, never a pass. An `excused` pair (a coaxial seat) is excused at the seat
/// pose alone, as the sampled sweeps excuse it: an overlap there is not measured against the
/// allowance (a contact there is still split), every other pose is certified. Deterministic.
#[allow(clippy::too_many_arguments)]
pub(crate) fn continuous_slide_status(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    mbox: &BBox,
    stat: Handle,
    sbox: &BBox,
    axis: [f64; 3],
    travel: f64,
    allowance: f64,
    excused: bool,
) -> Status {
    let mut budget = allowance;
    slide_split(
        backend,
        (moving, *mbox),
        (stat, *sbox),
        axis,
        (travel, allowance, excused),
        (&mut Vec::new(), &mut budget),
    )
}

/// One node of [`continuous_slide_status`]'s split tree (`limits`: its travel, allowance and
/// seat excuse; a part of an excused pair keeps the excuse): `planes` are the planes split at
/// on the way here (never split at again), `budget` what is left of the allowance for the
/// slabs of the whole tree (mm³).
fn slide_split(
    backend: &mut impl GeometryBackend,
    (moving, mbox): (Handle, BBox),
    (stat, sbox): (Handle, BBox),
    axis: [f64; 3],
    limits: (f64, f64, bool),
    (planes, budget): (&mut Vec<([f64; 3], f64)>, &mut f64),
) -> Status {
    let (travel, allowance, excused) = limits;
    let at = match slide_level(
        backend, moving, &mbox, stat, &sbox, axis, travel, allowance, excused,
    ) {
        Slide::Clear => return Status::Pass,
        Slide::Collide => return Status::Fail,
        Slide::Open => return Status::Indeterminate,
        Slide::Contact(at) => at,
    };
    if planes.len() >= SLIDE_SPLIT_DEPTH {
        return Status::Indeterminate;
    }
    // The plane they touch in at that pose (found on the meshes; which plane only chooses
    // the certificate tried — the split holds at any plane along the axis).
    let mark = backend.arena_mark();
    let plane = (|| {
        let posed = translate_sample(backend, moving, axis, at).ok()?;
        let mi = backend.collision_mesh(posed)?;
        let si = backend.collision_mesh(stat)?;
        crate::collide::contact_plane(&mi, &si, planes)
    })();
    if backend.arena_truncate(mark).is_err() {
        return Status::Indeterminate;
    }
    let Some((n, c)) = plane else {
        return Status::Indeterminate;
    };
    // The moving body's shadow on the plane (its box's), and how far the plane drifts for
    // it over the travel.
    let ext: [f64; 3] = std::array::from_fn(|k| mbox.max[k] - mbox.min[k]);
    let shadow =
        n[0].abs() * ext[1] * ext[2] + n[1].abs() * ext[0] * ext[2] + n[2].abs() * ext[0] * ext[1];
    // Only a motion INTO the still body (against `n`) widens the slab; leaving it narrows it.
    let drift = (-(n[0] * axis[0] + n[1] * axis[1] + n[2] * axis[2])).max(0.0) * travel;
    // An eighth of the allowance per slab (`(2ε + δ)·A ≤ 3ε·A`), never thinner than the
    // kernel's tolerance; the slab actually cut is charged to the tree's budget.
    let eps = (allowance / (8.0 * 3.0 * shadow.max(1e-9))).max(SLIDE_SLAB_MIN_MM);
    let slab = (2.0 * eps + drift) * shadow;
    if !(eps.is_finite() && slab.is_finite() && drift <= eps && slab <= *budget) {
        return Status::Indeterminate;
    }
    *budget -= slab;
    let clip = |backend: &mut _, h: Handle, around: &BBox, n: [f64; 3], c: f64| {
        slide_clip(backend, h, around, n, c)
    };
    let neg = n.map(|x| -x);
    let (Ok(upper), Ok(lower)) = (
        clip(backend, stat, &sbox, n, c + eps),
        clip(backend, moving, &mbox, neg, -(c - eps)),
    ) else {
        return Status::Indeterminate;
    };
    planes.push((n, c));
    let mut st = Status::Pass;
    if let Some(upper) = upper {
        st = worst(
            st,
            slide_split(
                backend,
                (moving, mbox),
                upper,
                axis,
                limits,
                (&mut *planes, &mut *budget),
            ),
        );
    }
    if st != Status::Fail {
        if let Some(lower) = lower {
            st = worst(
                st,
                slide_split(
                    backend,
                    lower,
                    (stat, sbox),
                    axis,
                    limits,
                    (&mut *planes, &mut *budget),
                ),
            );
        }
    }
    planes.pop();
    st
}

/// Body `h` (box `around`) clipped to the half-space `n · x ≥ c`, with its box: `None` when
/// nothing of it is there; `Err` when the kernel cannot cut or measure it.
fn slide_clip(
    backend: &mut impl GeometryBackend,
    h: Handle,
    around: &BBox,
    n: [f64; 3],
    c: f64,
) -> Result<Option<(Handle, BBox)>, ()> {
    let hs = crate::motion_check::half_space(backend, n, c, around).map_err(|_| ())?;
    let cut = backend.intersect(h, hs).map_err(|_| ())?;
    let v = backend.volume(cut).map_err(|_| ())?;
    if !v.is_finite() {
        return Err(());
    }
    if v <= 1e-12 {
        // (An open surface has no volume, and is still in the way.)
        return match backend.has_open_surface(cut) {
            Ok(false) => Ok(None),
            _ => Err(()),
        };
    }
    let b = backend.measure_bbox(cut).map_err(|_| ())?;
    Ok(Some((cut, trusted_box(&b).ok_or(())?)))
}

/// What one measured pose of [`slide_level`] tells.
enum SlidePose {
    /// Apart by more than the reach asked for: every pose within it is apart.
    Apart,
    /// Apart, but not by that reach: halve.
    Halve,
    /// Decided ([`Slide::Collide`], [`Slide::Contact`], [`Slide::Open`]).
    Stop(Slide),
}

/// One level of [`continuous_slide_status`]: the travel's offsets where the boxes meet,
/// bisected — an interval is clear when its midpoint is apart by more than its half-length
/// (the meshes' proven gap first, then the kernel's), a pose above the allowance is a
/// collision, a touching one the contact to split, any other interval is halved — in
/// increasing offset, within [`SLIDE_POSES`] poses. The seat (offset `0`) is measured first:
/// a body leaving a face it rests on touches there only, where no midpoint ever lands (an
/// `excused` seat's overlap is not judged there: [`continuous_slide_status`]).
#[allow(clippy::too_many_arguments)]
fn slide_level(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    mbox: &BBox,
    stat: Handle,
    sbox: &BBox,
    axis: [f64; 3],
    travel: f64,
    allowance: f64,
    excused: bool,
) -> Slide {
    let speed = axis[0].hypot(axis[1]).hypot(axis[2]);
    // No travel, or no direction to travel in: nothing to certify (a group's retraction is
    // always past the assembly's extent).
    if !(travel.is_finite() && travel > 0.0 && speed.is_finite() && speed > 0.0) {
        return Slide::Open;
    }
    // The offsets where the boxes (with the touch margin) meet.
    let (mut lo, mut hi) = (0.0_f64, travel);
    for (k, d) in axis.into_iter().enumerate() {
        let start = sbox.min[k] - mbox.max[k] - SLIDE_TOUCH_MM;
        let end = sbox.max[k] - mbox.min[k] + SLIDE_TOUCH_MM;
        if d == 0.0 {
            if start > 0.0 || end < 0.0 {
                return Slide::Clear;
            }
        } else {
            let (a, b) = (start / d, end / d);
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
        }
    }
    if lo > hi {
        return Slide::Clear;
    }
    let meshes = if crate::collide::enabled() {
        backend
            .collision_mesh(moving)
            .zip(backend.collision_mesh(stat))
    } else {
        None
    };
    let pose = |backend: &mut _, at: f64, reach: f64| {
        slide_pose(
            backend,
            meshes.as_ref(),
            (moving, stat),
            axis,
            at,
            reach * speed,
            allowance,
        )
    };
    if lo <= 0.0 {
        match pose(backend, 0.0, 0.0) {
            SlidePose::Apart => {}
            SlidePose::Halve => return Slide::Open,
            // An excused seat's overlap (or its unmeasured one) is not judged, as the
            // sampled sweeps skip it; a contact there is still split.
            SlidePose::Stop(Slide::Collide | Slide::Open) if excused => {}
            SlidePose::Stop(s) => return s,
        }
    }
    let mut intervals = vec![(lo, hi)];
    let mut poses = 0usize;
    while let Some((lo, hi)) = intervals.pop() {
        poses += 1;
        if poses > SLIDE_POSES {
            return Slide::Open;
        }
        let half = 0.5 * (hi - lo);
        let mid = lo + half;
        match pose(backend, mid, half) {
            SlidePose::Apart => {}
            // Apart, but by less than an interval this short travels: nothing left to halve.
            SlidePose::Halve if half * speed <= SLIDE_TOUCH_MM => return Slide::Open,
            SlidePose::Halve => intervals.extend([(mid, hi), (lo, mid)]),
            SlidePose::Stop(s) => return s,
        }
    }
    Slide::Clear
}

/// `moving` carried `at` mm along `axis` against `stat` ([`slide_level`]): apart by more
/// than `reach` mm (the meshes' proven gap, else the kernel's separation), above the
/// allowance (the meshes' proof, else the kernel's common volume), touching (the kernel's
/// separation at most [`SLIDE_TOUCH_MM`]), or apart by less.
fn slide_pose(
    backend: &mut impl GeometryBackend,
    meshes: Option<&(crate::collide::MeshInstance, crate::collide::MeshInstance)>,
    (moving, stat): (Handle, Handle),
    axis: [f64; 3],
    at: f64,
    reach: f64,
    allowance: f64,
) -> SlidePose {
    let need = reach + SLIDE_TOUCH_MM;
    if let Some((mi, si)) = meshes {
        let posed = mi.moved(&Transform::translation(
            axis[0] * at,
            axis[1] * at,
            axis[2] * at,
        ));
        match crate::collide::judge(&posed, si, allowance, need + 1.0) {
            // The real solids' gap (both meshes' deviations taken off).
            crate::collide::Verdict::Apart(d) if d > need => return SlidePose::Apart,
            crate::collide::Verdict::Collide => return SlidePose::Stop(Slide::Collide),
            _ => {}
        }
    }
    let mark = backend.arena_mark();
    let probe = (|| {
        let posed = translate_sample(backend, moving, axis, at).ok()?;
        if backend.separation_exceeds(posed, stat, need).ok()? {
            return Some(SlidePose::Apart);
        }
        let v = backend.common_volume(posed, stat).ok()?;
        match decide_overlap(v, allowance) {
            Status::Fail => return Some(SlidePose::Stop(Slide::Collide)),
            Status::Indeterminate => return Some(SlidePose::Stop(Slide::Open)),
            Status::Pass => {}
        }
        let gap = backend.separation(posed, stat).ok()?;
        Some(if !gap.is_finite() {
            SlidePose::Stop(Slide::Open)
        } else if gap <= SLIDE_TOUCH_MM {
            SlidePose::Stop(Slide::Contact(at))
        } else {
            SlidePose::Halve
        })
    })();
    if backend.arena_truncate(mark).is_err() {
        return SlidePose::Stop(Slide::Open);
    }
    probe.unwrap_or(SlidePose::Stop(Slide::Open))
}

/// Rotate `handle` about the mating-axis LINE — the axis DIRECTION `axis_dir` passing through
/// the point `axis_loc` (mm) — by `angle` radians. This is the general-axis twist the
/// assembly-motion **M3** search applies to a trapped part.
///
/// [`GeometryBackend::rotate`] rotates about an axis through the ORIGIN, so a line offset from
/// the origin is handled by conjugating with a translate: shift `axis_loc` to the origin, rotate
/// about `axis_dir`, shift back. Translating ALONG the axis before/after a rotation about it is a
/// no-op, so only the PERPENDICULAR offset of `axis_loc` matters — passing the exact on-axis
/// point the M1 recovery returns is correct regardless of where along the line it sits.
///
/// `angle == 0.0` is the identity (the handle is returned unchanged, no kernel op). A zero /
/// degenerate `axis_dir` surfaces as the backend's clean `Err` (never a panic). Deterministic.
pub fn rotate_about_axis(
    backend: &mut impl GeometryBackend,
    handle: Handle,
    axis_dir: [f64; 3],
    axis_loc: [f64; 3],
    angle: f64,
) -> GeometryResult<Handle> {
    if angle == 0.0 {
        return Ok(handle);
    }
    let on_axis = axis_loc == [0.0, 0.0, 0.0];
    // Shift the axis line to pass through the origin (skip the no-op when it already does).
    let shifted = if on_axis {
        handle
    } else {
        backend.translate(handle, -axis_loc[0], -axis_loc[1], -axis_loc[2])?
    };
    let rotated = backend.rotate(shifted, axis_dir[0], axis_dir[1], axis_dir[2], angle)?;
    if on_axis {
        Ok(rotated)
    } else {
        backend.translate(rotated, axis_loc[0], axis_loc[1], axis_loc[2])
    }
}

/// CONSERVATIVE intermediate-TWIST clearance sweep — the assembly-motion **M3** primitive that
/// proves the ROTATION from the mounted pose to a candidate twist is ITSELF collision-free (the
/// codex soundness bar: "a lug that clears at θ but jams mid-twist must be caught, not just the
/// final rotated pose").
///
/// Samples the twist from `0` (the mounted pose) up to `total_angle` at a bounded number of
/// intermediate angles — the count from [`conservative_sample_count`] over
/// `(total_angle, angle_step)`, so the realized angular step is `<= angle_step`. The caller
/// derives `angle_step` from the MEASURED linear safe-step and the part's outermost radius, so
/// the arc a feature travels between two samples never exceeds that safe-step and a rotating
/// feature cannot tunnel a static in the gap. At each sample `moving_mounted` is rotated about
/// the mating-axis line (`axis_dir` through `axis_loc`) and [`GeometryBackend::common_volume`] is
/// measured against every static. Reports on the [`Status`] lattice:
///
///  - `Fail`          — some intermediate rotation confidently INTERPENETRATES a static: the
///    twist JAMS mid-rotation (a ramp / detent / stop), so the candidate is not a clean unlock;
///  - `Pass`          — EVERY sampled rotation (both endpoints included) is a confident clear;
///  - `Indeterminate` — no confident jam, but a near-contact / unmeasured sample, a backend
///    error (the no-kernel stub), a non-finite sample, or no establishable step within the
///    bounded cap. An unmeasured sample is NEVER treated as clear.
///
/// `angle_step` is the conservative ANGULAR step (radians). A NEW entry point: the shipped +Z
/// insertion-order solver is untouched. Deterministic: fixed sample order, every iteration a
/// `Vec`; bounded/total: the sample count is hard-capped at [`MAX_SAMPLES`].
pub fn conservative_twist_clearance(
    backend: &mut impl GeometryBackend,
    moving_mounted: Handle,
    statics: &[Handle],
    axis_dir: [f64; 3],
    axis_loc: [f64; 3],
    total_angle: f64,
    angle_step: f64,
) -> Status {
    if statics.is_empty() {
        // Nothing to collide with while turning: the rotation is trivially clear.
        return Status::Pass;
    }
    // `total_angle` MAY be signed: the M3 caller picks the rotational DIRECTION (a bayonet
    // unlocks the SHORT reverse way, not the long way round through the lock), so the sweep runs
    // 0 → total_angle for either sign. The sample count uses the MAGNITUDE (the arc length to
    // cover); the per-sample `phi` below is the signed fraction, so the density bound holds
    // regardless of direction.
    let Some(samples) = conservative_sample_count(total_angle.abs(), angle_step) else {
        // No safe angular step could be established within the bounded cap ⇒ we cannot PROVE
        // the rotation clear ⇒ Indeterminate, never a coarser silent Pass.
        return Status::Indeterminate;
    };
    let mut saw_indeterminate = false;
    let dbg = std::env::var("DATUM_INFER_DEBUG").is_ok();
    let mut max_v = 0.0_f64;
    let mut max_phi = 0.0_f64;
    for s in 0..samples {
        // A twist from 0 (mounted, sample 0) up to `total_angle` (the final rotated pose, the
        // last sample) — INCLUSIVE of both endpoints, so the final pose is proved clear too.
        let phi = if samples <= 1 {
            total_angle
        } else {
            total_angle * (s as f64) / ((samples - 1) as f64)
        };
        if !phi.is_finite() {
            // Defense in depth: a non-finite angle must never reach the kernel.
            saw_indeterminate = true;
            continue;
        }
        let rotated = match rotate_about_axis(backend, moving_mounted, axis_dir, axis_loc, phi) {
            Ok(h) => h,
            Err(_) => {
                // Could not build the rotated geometry: this sample is unmeasured.
                saw_indeterminate = true;
                continue;
            }
        };
        for &other in statics {
            match backend.common_volume(rotated, other) {
                // A SWEPT twist drives the body THROUGH the gap ⇒ the STRICT motion allowance
                // (a lug that gouges the roof mid-twist is a real jam, not a press fit).
                Ok(v) => {
                    if dbg && v.is_finite() && v > max_v {
                        max_v = v;
                        max_phi = phi;
                    }
                    match decide_overlap(v, MOTION_CLEARANCE_ALLOWANCE) {
                        Status::Fail => {
                            if dbg {
                                eprintln!(
                                    "[twist_clr] JAM total={:.1}deg samples={} at phi={:.1}deg v={:.4}mm3 allow={:.3}",
                                    total_angle.to_degrees(),
                                    samples,
                                    phi.to_degrees(),
                                    v,
                                    MOTION_CLEARANCE_ALLOWANCE
                                );
                            }
                            return Status::Fail; // a confident jam mid-twist
                        }
                        Status::Indeterminate => saw_indeterminate = true,
                        Status::Pass => { /* clear at this sample */ }
                    }
                }
                Err(_) => saw_indeterminate = true,
            }
        }
    }
    if dbg {
        eprintln!(
            "[twist_clr] total={:.1}deg samples={} max_overlap={:.4}mm3 at phi={:.1}deg -> {}",
            total_angle.to_degrees(),
            samples,
            max_v,
            max_phi.to_degrees(),
            if saw_indeterminate {
                "Indeterminate"
            } else {
                "Pass"
            }
        );
    }
    if saw_indeterminate {
        Status::Indeterminate
    } else {
        Status::Pass
    }
}

/// The SHORTEST-ARC rotation that carries the world `+Z` axis `(0, 0, 1)` onto
/// `target_unit`, as the `(ax, ay, az, angle)` tuple [`GeometryBackend::rotate`]
/// expects (rotation axis direction + angle in radians, about the origin).
///
/// M2 builds an insert on `+Z`; to seat it on an arbitrary entry face it must first
/// rotate the insert's `+Z` onto that face's outward normal — this gives that
/// rotation. The result is the minimal rotation (the geodesic on the unit sphere from
/// `+Z` to the target), so the insert is not gratuitously spun about its own axis.
///
/// `target_unit` is ASSUMED to be a unit vector (length 1). The two degenerate
/// endpoints are handled DETERMINISTICALLY so the same input is always the same output:
///
///  - `target ≈ +Z` (parallel)      ⇒ the IDENTITY rotation: axis `(0, 0, 1)`, angle `0`;
///  - `target ≈ −Z` (antiparallel)  ⇒ a `π` rotation about a CANONICAL perpendicular
///    axis, `+X = (1, 0, 0)` (the cross product is degenerate here, so a fixed
///    perpendicular is chosen rather than an unstable one);
///  - otherwise                     ⇒ axis = `normalize(cross(+Z, target))`,
///    angle = `acos(clamp(dot(+Z, target), −1, 1))`.
///
/// Pure arithmetic, no kernel, no allocation — bit-identical for a given input.
pub fn align_z_to(target_unit: [f64; 3]) -> (f64, f64, f64, f64) {
    // The threshold for treating the target as (anti)parallel to +Z. At |z| this close
    // to 1 the perpendicular component is ~sqrt(2*EPS) ~ 1.5e-4, far below any face
    // normal's meaningful tilt, so the canonical degenerate handling kicks in cleanly.
    const PARALLEL_EPS: f64 = 1.0e-9;
    let dot = target_unit[2]; // dot(+Z, target) = target.z (since +Z = (0,0,1))

    // Parallel to +Z: identity rotation (no spin). A canonical axis keeps it stable.
    if dot >= 1.0 - PARALLEL_EPS {
        return (0.0, 0.0, 1.0, 0.0);
    }
    // Antiparallel to −Z: cross(+Z, target) ≈ 0 (no well-defined shortest-arc axis), so
    // pick the CANONICAL perpendicular +X and rotate by π. Deterministic by fiat.
    if dot <= -1.0 + PARALLEL_EPS {
        return (1.0, 0.0, 0.0, std::f64::consts::PI);
    }

    // General case: the rotation axis is cross(+Z, target), normalized; the angle is the
    // included angle acos(clamp(dot, -1, 1)). cross((0,0,1), (x,y,z)) = (-y, x, 0).
    let cx = -target_unit[1];
    let cy = target_unit[0];
    let cz = 0.0;
    let len = (cx * cx + cy * cy + cz * cz).sqrt();
    // `len` is the sine of the included angle; it is > 0 here because the (anti)parallel
    // cases were already returned, so the normalize is safe.
    let (ax, ay, az) = (cx / len, cy / len, cz / len);
    let angle = dot.clamp(-1.0, 1.0).acos();
    (ax, ay, az, angle)
}

/// The `+Z` offset (mm) of insertion sample `s` (`0..samples`): a linear sweep from
/// the retracted start (`retraction`, sample `0`) down to the seat (`0.0`, the last
/// sample). With a single sample the offset is just the seat.
fn sample_offset(retraction: f64, samples: usize, s: usize) -> f64 {
    if samples <= 1 {
        return 0.0;
    }
    let t = s as f64 / (samples - 1) as f64; // 0.0 -> 1.0
    retraction * (1.0 - t)
}

/// Build the candidate's geometry RETRACTED to a sample: its seated handle
/// translated along the unit insertion `axis` by `offset`. An `offset` of zero is
/// the seat itself (no translate). Returns the placed handle, or a backend error
/// (mapped to an unmeasured sample) — never a panic.
///
/// `axis` is the unit insertion–withdrawal direction; for the legacy assembly-graph
/// sweep it is `[0.0, 0.0, 1.0]`, so the translate is exactly `(0, 0, offset)` and
/// the current `+Z` path is numerically unchanged.
pub(crate) fn translate_sample(
    backend: &mut impl GeometryBackend,
    handle: Handle,
    axis: [f64; 3],
    offset: f64,
) -> Result<Handle, ()> {
    if offset == 0.0 {
        return Ok(handle);
    }
    // A query only: the shared geometry under a location (no copy).
    backend
        .locate(
            handle,
            [0.0; 3],
            0.0,
            [axis[0] * offset, axis[1] * offset, axis[2] * offset],
        )
        .map_err(|_| ())
}

/// The intrinsic axial (`+Z`) height (mm) of an assembly member, for the retraction
/// standoff — SAFE against the imported-solid under-count.
///
/// Prefers the exact IR height ([`crate::history::shape_height`]): for an on-axis
/// primitive (`Cylinder`/`Gear`/`Box`/`BoreHole`) it is cheap, deterministic, and the
/// numeric path is unchanged (so every IR-primitive insertion-order test stays
/// bit-identical). For a member with NO IR-readable height — an imported B-rep
/// ([`crate::ir::ShapeKind::ImportedSolid`]/`ImportedAssembly`) or a `union` — it MEASURES
/// the placed solid's `+Z` extent via [`GeometryBackend::bounding_extent`] (the same
/// bounding-box span `build` / discharge measure) instead of the old silent
/// `unwrap_or(0.0)`, which UNDER-counted the retraction (the UNSAFE direction: a
/// too-low retracted start can report a colliding pull as clear).
///
/// A genuinely-unknowable height — no placed handle, no kernel, or a non-finite /
/// negative measurement — returns `None`, which the caller routes to `Indeterminate`,
/// NEVER a fabricated `0.0`. Deterministic: one IR-height read or one bounding-box span.
fn member_axial_height(
    design: &Design,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
    shape: crate::ir::ShapeId,
) -> Option<f64> {
    // Exact IR height for an on-axis primitive: cheap, deterministic, unchanged path.
    if let Some(h) = crate::history::shape_height(design, shape) {
        return if h.is_finite() && h >= 0.0 {
            Some(h)
        } else {
            None
        };
    }
    // No IR-readable height (imported B-rep / union): MEASURE the placed solid's
    // `+Z` extent rather than under-count it as 0.0. A missing placed handle, no
    // kernel, or a non-finite / negative span is genuinely unknowable => None (=>
    // Indeterminate at the caller), never a fabricated 0.0.
    let handle = placement_of(placements, shape)?;
    match backend.bounding_extent(handle, 0.0, 0.0, 1.0) {
        Ok(h) if h.is_finite() && h >= 0.0 => Some(h),
        _ => None,
    }
}

/// The retracted-start offset (mm): the assembly's top `+Z` extent (the highest
/// solved member top) PLUS the tallest member's own height PLUS
/// [`RETRACTION_MARGIN_MM`]. Adding the tallest height guarantees a retracted part's
/// own body — translated up by this offset — starts FULLY above the assembly's
/// `+Z` extent (its base clears the stack top, and even its full height clears it by
/// the margin), so sample `0` is genuinely clear.
///
/// Each member's height comes from [`member_axial_height`]: the exact IR height for an
/// on-axis primitive, else a MEASURED bounding-box span for an imported B-rep. A member
/// whose height is genuinely unknowable (no IR height AND unmeasurable) yields `None` —
/// the whole offset is then unknowable, so we return `None` and the caller routes the
/// insertion order to `Indeterminate` rather than silently under-counting the standoff.
/// A defined result is always finite and positive.
fn retraction_offset(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
) -> Option<f64> {
    let mut extent = 0.0_f64;
    let mut max_height = 0.0_f64;
    for (member, part) in graph.parts.iter().enumerate() {
        let base = solved
            .placement(member)
            .map(|tf: Transform| tf.trans[2])
            .unwrap_or(0.0);
        // The member's intrinsic +Z height: exact IR height, else a MEASURED extent
        // (imported B-rep). A genuinely-unknowable height => the whole offset is
        // unknowable => Indeterminate, never a silent 0.0 under-count.
        let height = member_axial_height(design, placements, backend, part.shape)?;
        if height > max_height {
            max_height = height;
        }
        let top = base + height;
        if top.is_finite() && top > extent {
            extent = top;
        }
    }
    let r = extent + max_height + RETRACTION_MARGIN_MM;
    Some(if r.is_finite() && r > 0.0 {
        r
    } else {
        RETRACTION_MARGIN_MM
    })
}

/// Whether `member` is eligible for the connector-consistent greedy frontier: it
/// either has at least one graph NEIGHBOUR already in the `placed` set (so it mates
/// onto something already built — the BFS-from-ground discipline), or it is FULLY
/// ISOLATED (no connector edges at all, so there is no mate to wait for; such a part
/// is independently flagged LOOSE). Deterministic scan over the edge list.
fn has_placed_neighbor_or_isolated(graph: &AssemblyGraph, member: usize, placed: &[bool]) -> bool {
    let mut has_any_edge = false;
    for e in &graph.edges {
        let neighbor = if e.a == member {
            Some(e.b)
        } else if e.b == member {
            Some(e.a)
        } else {
            None
        };
        if let Some(n) = neighbor {
            has_any_edge = true;
            if placed.get(n).copied().unwrap_or(false) {
                return true;
            }
        }
    }
    // Isolated (no edges) => nothing to wait for; otherwise it must wait for a placed
    // neighbour.
    !has_any_edge
}

/// Whether members `i` and `j` are directly joined by a [`ConnectorKind::Coaxial`]
/// connector — an intended shaft-in-bore seat whose solids overlap by design.
/// Deterministic scan over the edge list (never a `HashMap`). Mirrors the collision
/// check's own coaxial-seat detector.
fn coaxially_mated(design: &Design, graph: &AssemblyGraph, i: usize, j: usize) -> bool {
    graph.edges.iter().any(|e| {
        let endpoints = (e.a == i && e.b == j) || (e.a == j && e.b == i);
        endpoints
            && design
                .connectors
                .get(e.connector)
                .map(|c| c.kind == ConnectorKind::Coaxial)
                .unwrap_or(false)
    })
}

/// Decide a [`Status`] for a measured common volume against a caller-supplied `allowance`
/// (mm³), with the near-boundary determinism band — the SAME discipline the
/// assembly-collision and accessibility checks use, so a tangent touch / boolean fuzz is not
/// a false collision and a knife-edge value is not confidently called. The SEATED /
/// insertion-order path passes the [`PRESS_FIT_ALLOWANCE`] (an intended static fit is
/// tolerated); the SWEPT-MOTION inference path passes the far stricter
/// [`MOTION_CLEARANCE_ALLOWANCE`] (a body must not drive through material).
///
///  - `<= allowance − eps`          => PASS (clear at this sample);
///  - within `eps` of the allowance => INDETERMINATE (knife-edge);
///  - `> allowance + eps`           => FAIL (a real collision at this sample).
///
/// A non-finite measurement is always INDETERMINATE.
fn decide_overlap(measured: f64, allowance: f64) -> Status {
    if !measured.is_finite() {
        return Status::Indeterminate;
    }
    let eps = NEAR_BOUNDARY_EPSILON;
    if (measured - allowance).abs() <= eps {
        return Status::Indeterminate;
    }
    if measured <= allowance {
        Status::Pass
    } else {
        Status::Fail
    }
}

/// One greedy pass's PICK over the `remaining` members (ascending member order): the
/// first CLEAR `preferred` member, else the first clear member — and, when nothing is
/// clear, whether any member was merely `Indeterminate` (so a stall is reported as
/// indeterminate, never a false "no order").
///
/// [`OrderSearch::Exhaustive`] evaluates every remaining member (the reference).
/// [`OrderSearch::Pruned`] tries the preferred members first and stops at the first
/// clear one, then the rest likewise — the same pick, since the first clear preferred
/// member wins whenever one exists and otherwise the first clear member overall is the
/// first clear non-preferred one. The `bool` is only meaningful when no member is picked;
/// then both searches have evaluated every member.
fn pick_candidate(
    remaining: &[usize],
    preferred: impl Fn(usize) -> bool,
    search: OrderSearch,
    mut status: impl FnMut(usize) -> Status,
) -> (Option<usize>, bool) {
    let mut any_indeterminate = false;
    match search {
        OrderSearch::Exhaustive => {
            let mut first_clear: Option<usize> = None;
            let mut first_clear_preferred: Option<usize> = None;
            for &m in remaining {
                match status(m) {
                    Status::Pass => {
                        first_clear.get_or_insert(m);
                        if first_clear_preferred.is_none() && preferred(m) {
                            first_clear_preferred = Some(m);
                        }
                    }
                    Status::Indeterminate => any_indeterminate = true,
                    Status::Fail => {}
                }
            }
            (first_clear_preferred.or(first_clear), any_indeterminate)
        }
        OrderSearch::Pruned => {
            let (first, rest): (Vec<usize>, Vec<usize>) =
                remaining.iter().partition(|&&m| preferred(m));
            for &m in first.iter().chain(rest.iter()) {
                match status(m) {
                    Status::Pass => return (Some(m), any_indeterminate),
                    Status::Indeterminate => any_indeterminate = true,
                    Status::Fail => {}
                }
            }
            (None, any_indeterminate)
        }
    }
}

/// The worse of two verdicts on the lattice `Fail` > `Indeterminate` > `Pass`.
fn worst(a: Status, b: Status) -> Status {
    match (a, b) {
        (Status::Fail, _) | (_, Status::Fail) => Status::Fail,
        (Status::Indeterminate, _) | (_, Status::Indeterminate) => Status::Indeterminate,
        _ => Status::Pass,
    }
}

/// The pruned search's per-PAIR verdict memo: `(moving member, other member)` →
/// [`Status`]. A pair's verdict never depends on which other members are present (see
/// the module docs), so it is computed once and reused by every later pass.
#[derive(Clone)]
struct PairMemo {
    n: usize,
    cells: Vec<Option<Status>>,
}

impl PairMemo {
    fn new(n: usize) -> Self {
        PairMemo {
            n,
            cells: vec![None; n.saturating_mul(n)],
        }
    }

    fn get(&self, m: usize, o: usize) -> Option<Status> {
        self.cells.get(m * self.n + o).copied().flatten()
    }

    fn set(&mut self, m: usize, o: usize, s: Status) {
        if let Some(c) = self.cells.get_mut(m * self.n + o) {
            *c = Some(s);
        }
    }

    fn clear(&mut self, m: usize, o: usize) {
        if let Some(c) = self.cells.get_mut(m * self.n + o) {
            *c = None;
        }
    }
}

/// Member `m`'s verdict as the WORST of `seed` (a member-level taint) and its per-pair
/// verdicts against every OTHER `present` member, each computed by `pair` at most once
/// (memoized). A memoized `Fail` decides the member before any new kernel work, and the
/// first `Fail` stops the scan — the worst verdict cannot get worse.
fn member_from_pairs(
    memo: &mut PairMemo,
    m: usize,
    present: &[bool],
    seed: Status,
    mut pair: impl FnMut(usize) -> Status,
) -> Status {
    let other = |o: &usize| *o != m && present[*o];
    if (0..present.len())
        .filter(other)
        .any(|o| memo.get(m, o) == Some(Status::Fail))
    {
        return Status::Fail;
    }
    let mut acc = seed;
    for o in (0..present.len()).filter(other) {
        let s = match memo.get(m, o) {
            Some(s) => s,
            None => {
                let s = pair(o);
                memo.set(m, o, s);
                s
            }
        };
        acc = worst(acc, s);
        if acc == Status::Fail {
            return Status::Fail;
        }
    }
    acc
}

/// Each member's graph neighbours (one entry per incident edge), built once — the
/// adjacency form of [`has_placed_neighbor_or_isolated`]'s edge scan.
fn neighbor_lists(graph: &AssemblyGraph) -> Vec<Vec<usize>> {
    let mut nb = vec![Vec::new(); graph.parts.len()];
    for e in &graph.edges {
        if let Some(l) = nb.get_mut(e.a) {
            l.push(e.b);
        }
        if e.b != e.a {
            if let Some(l) = nb.get_mut(e.b) {
                l.push(e.a);
            }
        }
    }
    nb
}

/// [`has_placed_neighbor_or_isolated`] over the prebuilt [`neighbor_lists`].
fn placed_neighbor_or_isolated(nb: &[Vec<usize>], member: usize, placed: &[bool]) -> bool {
    nb.get(member)
        .is_none_or(|l| l.is_empty() || l.iter().any(|&x| placed.get(x).copied().unwrap_or(false)))
}

/// Whether a still-`present` member depends on `m` (its BFS parent edge touches `m`) —
/// the located search's leaf test, as the exhaustive reference scans it.
fn has_dependents(
    graph: &AssemblyGraph,
    parents: &[Option<usize>],
    present: &[bool],
    m: usize,
) -> bool {
    (1..present.len()).any(|c| {
        present[c]
            && parents[c]
                .and_then(|ei| graph.edges.get(ei))
                .is_some_and(|e| (e.a == m || e.b == m) && c != m)
    })
}

/// The members `c`'s BFS parent edge makes depend-targets of `c` (the edge's endpoints
/// other than `c`, deduplicated) — the incremental form of [`has_dependents`].
fn parent_touch(graph: &AssemblyGraph, parents: &[Option<usize>], c: usize) -> [Option<usize>; 2] {
    let Some(e) = parents
        .get(c)
        .copied()
        .flatten()
        .and_then(|ei| graph.edges.get(ei))
    else {
        return [None, None];
    };
    [
        (e.a != c).then_some(e.a),
        (e.b != c && e.b != e.a).then_some(e.b),
    ]
}

/// The `+Z` search's pruned tables: each member's seated handle and conservative box,
/// the coaxial seats, and the per-pair memo.
struct PlusZTables {
    handles: Vec<Option<Handle>>,
    boxes: Vec<Option<BBox>>,
    coax: CoaxialPairs,
    memo: PairMemo,
}

impl PlusZTables {
    /// [`insertion_status`] as the worst of memoized, box-gated per-pair sweeps.
    fn status(
        &mut self,
        backend: &mut impl GeometryBackend,
        candidate: usize,
        placed: &[bool],
        sweep: Sweep,
    ) -> Status {
        let Some(cand) = self.handles.get(candidate).copied().flatten() else {
            return Status::Indeterminate;
        };
        let (handles, boxes, coax) = (&self.handles, &self.boxes, &self.coax);
        member_from_pairs(&mut self.memo, candidate, placed, Status::Pass, |o| {
            match handles[o] {
                // An unresolved placed part cannot be ruled out as a blocker.
                None => Status::Indeterminate,
                Some(h) => sweep_pair(
                    backend,
                    cand,
                    boxes[candidate].as_ref(),
                    [0.0, 0.0, 1.0],
                    sweep.retraction,
                    sweep.samples,
                    h,
                    boxes[o].as_ref(),
                    coax.contains(candidate, o),
                    PRESS_FIT_ALLOWANCE,
                ),
            }
        })
    }
}

/// The located search's per-member tables (built once; a MANEUVER moves a cluster's
/// handles and boxes).
#[derive(Clone)]
struct LocatedGeom<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    /// The hardware ([`hardware`]). Every table below has an entry per member, then one per
    /// item (`None`: unmeasured, never in).
    items: Vec<Option<hardware::Item>>,
    /// The environment geometry that goes along with a part ([`aboard`]).
    aboard: Aboard,
    /// Each member's seated handle.
    handles: Vec<Handle>,
    /// Each member's measured box (the retraction is derived from it).
    boxes: Vec<BBox>,
    /// The same boxes where they can be trusted as enclosures (`None` gates nothing).
    sboxes: Vec<Option<BBox>>,
    /// Each member's candidate withdrawals (axis + retraction), in their canonical order: one
    /// for a member with a single parent axis, every direction of [`both_ways_axes`]
    /// otherwise. The axes are constant for the whole search; the retractions span the
    /// assembly's extent, so a maneuver refreshes them ([`apply_move`]) — all but a lock
    /// collar's slide travel.
    cands: Vec<Vec<Candidate>>,
    /// Whether the member's retraction is a lock collar's slide travel (constant).
    slid: Vec<bool>,
    /// Where each member's DIAGONAL second legs start in `cands` (its length when it has
    /// none): the prefill batches never cross into them, so a part that leaves on an
    /// axis-aligned candidate never has its diagonal ones judged.
    diag_from: Vec<usize>,
    /// Whether the member's candidates are [`both_ways_axes`] (each candidate's sweep then
    /// adds the [`near_seat`] sweep: a direction may point INTO a body it touches).
    both_ways: Vec<bool>,
    /// Each member's joint motion.
    motions: Vec<JointMotion>,
    /// Each member's OTHER coaxial snap joints (W6b closed chains, [`extra_snaps`]).
    extra: Vec<ExtraSnaps>,
    coax: CoaxialPairs,
    /// Printed screws: each hole part with its thread zone cut away ([`ScrewCut`]). The
    /// screw and its hole part may overlap inside the zone (the engaged thread turning in);
    /// anything outside it still collides.
    screw_cuts: Vec<ScrewCut>,
    /// The sweeps judged so far ([`Self::swept`]).
    sweeps: SweepMemo,
    /// Their mesh halves planned ahead ([`PlanMemo`]).
    plans: PlanMemo,
    /// Their kernel halves ([`ResolveMemo`]).
    resolves: ResolveMemo,
    /// The corners' collision meshes ([`CornerMeshes`]).
    corner_meshes: CornerMeshes,
    /// What was cut out of bodies without a collision mesh ([`pieces`]).
    pieces: pieces::Pieces,
}

/// Where a memoized sweep's moving body starts ([`LocatedGeom::swept`]): a shape itself, or
/// that shape carried `dist` mm along a unit `axis` first (the corner of an L-shaped
/// withdrawal; floats by their bits).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum SweepFrom {
    Seat(Handle),
    Corner(Handle, [u64; 3], u64),
}

impl SweepFrom {
    fn corner(h: Handle, axis: [f64; 3], dist: f64) -> Self {
        SweepFrom::Corner(h, axis.map(f64::to_bits), dist.to_bits())
    }

    /// The moving body itself: the shape, or a new corner (`Err` when the backend cannot
    /// build it).
    fn build(self, backend: &mut impl GeometryBackend) -> Result<Handle, ()> {
        match self {
            SweepFrom::Seat(h) => Ok(h),
            SweepFrom::Corner(h, a, d) => {
                translate_sample(backend, h, a.map(f64::from_bits), f64::from_bits(d))
            }
        }
    }
}

/// Every input of one [`sweep_pair`] of a pair verdict ([`LocatedGeom::swept`]).
#[derive(Clone, Copy, Debug)]
struct SweepSpec {
    from: SweepFrom,
    mbox: Option<BBox>,
    axis: [f64; 3],
    travel: f64,
    samples: usize,
    stat: Handle,
    sbox: Option<BBox>,
    excused: bool,
    allowance: f64,
}

impl SweepSpec {
    fn key(&self) -> SweepKey {
        SweepKey {
            from: self.from,
            mbox: self.mbox.as_ref().map(box_bits),
            axis: self.axis.map(f64::to_bits),
            travel: self.travel.to_bits(),
            samples: self.samples,
            stat: self.stat,
            sbox: self.sbox.as_ref().map(box_bits),
            excused: self.excused,
            allowance: self.allowance.to_bits(),
        }
    }
}

/// A keyed member's assembly turn against one static body ([`twist_pair`]).
#[derive(Clone, Copy, Debug)]
struct TwistSpec {
    body: Handle,
    body_box: Option<BBox>,
    stat: Handle,
    sbox: Option<BBox>,
    twist: Twist,
}

impl TwistSpec {
    fn status(&self, backend: &mut impl GeometryBackend) -> Status {
        twist_pair(
            backend,
            self.body,
            self.body_box.as_ref(),
            self.stat,
            self.sbox.as_ref(),
            self.twist,
        )
    }
}

/// What one pair verdict judges ([`LocatedGeom::pair_specs`]): the keyed turn, then the
/// sweeps in order; the verdict is the worst of them (a `Fail` anywhere decides it).
#[derive(Clone, Debug)]
struct PairSpecs {
    twist: Option<TwistSpec>,
    sweeps: Vec<SweepSpec>,
}

/// Every input of one [`sweep_pair`] ([`LocatedGeom::swept`]): the moving body, the static
/// handle, the boxes, the axis, travel and sample count, the seat excuse and the allowance —
/// floats by their bits. A handle names one immutable shape for the backend's lifetime (a
/// released slot comes back under a new generation), so equal keys are the same sweep.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct SweepKey {
    from: SweepFrom,
    mbox: Option<[u64; 6]>,
    axis: [u64; 3],
    travel: u64,
    samples: usize,
    stat: Handle,
    sbox: Option<[u64; 6]>,
    excused: bool,
    allowance: u64,
}

fn box_bits(b: &BBox) -> [u64; 6] {
    [
        b.min[0].to_bits(),
        b.min[1].to_bits(),
        b.min[2].to_bits(),
        b.max[0].to_bits(),
        b.max[1].to_bits(),
        b.max[2].to_bits(),
    ]
}

/// The verdicts of the sweeps judged so far ([`LocatedGeom::swept`]). Behind a lock only so
/// the geometry can be shared with the parallel mesh judgement; it is read and written on
/// the search's thread alone. A clone (a maneuver's trial geometry) shares it: every key
/// names its shapes and boxes exactly, so a verdict holds wherever its key comes up.
#[derive(Clone, Default)]
struct SweepMemo(std::sync::Arc<std::sync::Mutex<BTreeMap<SweepKey, Status>>>);

impl SweepMemo {
    fn get(&self, key: &SweepKey) -> Option<Status> {
        self.0.lock().ok().and_then(|m| m.get(key).copied())
    }

    fn set(&self, key: SweepKey, st: Status) {
        if let Ok(mut m) = self.0.lock() {
            m.insert(key, st);
        }
    }
}

/// The mesh halves ([`mesh_sweep_plan`]) of the sweeps of [`LocatedGeom::swept`] planned
/// ahead of their kernel halves, by their [`SweepKey`] (shared like [`SweepMemo`]). Only a
/// sweep [`sweep_pair`] would plan on the meshes is stored: its box gate open, both bodies
/// meshed.
#[derive(Clone, Default)]
struct PlanMemo(std::sync::Arc<std::sync::Mutex<BTreeMap<SweepKey, MeshSweep>>>);

impl PlanMemo {
    fn get(&self, key: &SweepKey) -> Option<MeshSweep> {
        self.0.lock().ok().and_then(|m| m.get(key).cloned())
    }

    fn set(&self, key: SweepKey, plan: MeshSweep) {
        if let Ok(mut m) = self.0.lock() {
            m.insert(key, plan);
        }
    }

    fn has(&self, key: &SweepKey) -> bool {
        self.0.lock().is_ok_and(|m| m.contains_key(key))
    }
}

/// The kernel half of one mesh sweep ([`resolve_offsets`]): the moving body by the
/// description it was built from, the static handle, the axis, the undecided offsets in
/// their order and the allowance — floats by their bits.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct ResolveKey {
    from: SweepFrom,
    stat: Handle,
    axis: [u64; 3],
    offsets: Vec<u64>,
    allowance: u64,
}

impl ResolveKey {
    fn of(from: SweepFrom, stat: Handle, axis: [f64; 3], offsets: &[f64], allowance: f64) -> Self {
        ResolveKey {
            from,
            stat,
            axis: axis.map(f64::to_bits),
            offsets: offsets.iter().map(|o| o.to_bits()).collect(),
            allowance: allowance.to_bits(),
        }
    }
}

/// The [`ResolveKey`] of `spec`'s kernel half at `offsets` (what [`LocatedGeom::swept_at`]
/// hands [`settle`]).
fn resolve_key(spec: &SweepSpec, offsets: &[f64]) -> ResolveKey {
    ResolveKey::of(spec.from, spec.stat, spec.axis, offsets, spec.allowance)
}

/// The collision meshes of the corners the sweeps start from ([`SweepFrom::Corner`]) by
/// their description (shared like [`SweepMemo`]), each kept once its corner is built and
/// meshed. A corner is its shape under a location: the backend meshes the shape itself and
/// reports the location as the pose, so every corner of one description meshes alike — but
/// each new corner handle would be meshed afresh.
#[derive(Clone, Default)]
struct CornerMeshes(
    std::sync::Arc<std::sync::Mutex<BTreeMap<SweepFrom, Option<crate::collide::MeshInstance>>>>,
);

impl CornerMeshes {
    fn get(&self, from: &SweepFrom) -> Option<Option<crate::collide::MeshInstance>> {
        self.0.lock().ok().and_then(|m| m.get(from).cloned())
    }

    fn set(&self, from: SweepFrom, mesh: Option<crate::collide::MeshInstance>) {
        if let Ok(mut m) = self.0.lock() {
            m.insert(from, mesh);
        }
    }
}

/// The kernel verdicts of [`resolve_offsets`] measured so far for the sweeps of
/// [`LocatedGeom::swept`] (shared like [`SweepMemo`]).
#[derive(Clone, Default)]
struct ResolveMemo(std::sync::Arc<std::sync::Mutex<BTreeMap<ResolveKey, Status>>>);

impl ResolveMemo {
    fn get(&self, key: &ResolveKey) -> Option<Status> {
        self.0.lock().ok().and_then(|m| m.get(key).copied())
    }

    fn set(&self, key: ResolveKey, st: Status) {
        if let Ok(mut m) = self.0.lock() {
            m.insert(key, st);
        }
    }
}

/// A printed screw's hole part with the region its THREAD may engage cut away
/// ([`crate::mechanism::thread_exemption`]), for each way the screw can leave along its axis.
#[derive(Clone, Copy, Debug)]
struct ScrewCut {
    connector: usize,
    hole: usize,
    screw: usize,
    /// The hole frame's `+Z` (into the hole, world).
    axis: [f64; 3],
    origin: [f64; 3],
    /// The screw leaving OUT of the hole (or across it): the cut hole part and its box.
    out: (Handle, Option<BBox>),
    /// The screw going DEEPER through the hole; `None`: nothing is exempt that way (the
    /// whole hole part is judged).
    deeper: Option<(Handle, Option<BBox>)>,
}

impl LocatedGeom<'_> {
    /// The hole part with its thread zone cut away, when `(a, b)` is a screw pair and `a`
    /// is its hole part, for the screw moving along `rel` relative to it (deeper into the
    /// hole: the deeper cut, else the way-out one). `None`: no exemption (the whole part).
    fn hole_cut(&self, a: usize, b: usize, rel: [f64; 3]) -> Option<(Handle, Option<BBox>)> {
        let sc = self
            .screw_cuts
            .iter()
            .find(|sc| sc.hole == a && sc.screw == b)?;
        let into = sc.axis[0] * rel[0] + sc.axis[1] * rel[1] + sc.axis[2] * rel[2];
        if into > 1e-9 {
            sc.deeper
        } else {
            Some(sc.out)
        }
    }

    /// What the members' retained joints add to their ways ([`InsertionOrder::joint_ways`]), where
    /// the assembly was solved: the `maneuvers` made since have moved the joints along.
    fn joint_ways(&self, maneuvers: &[Maneuver]) -> BTreeMap<usize, JointWay> {
        let solved = |m: usize, at: [f64; 3]| {
            let own = maneuvers.iter().filter(|mv| mv.members.contains(&m));
            own.fold(at, |at, mv| {
                std::array::from_fn(|k| at[k] - mv.axis[k] * mv.distance)
            })
        };
        (0..self.graph.parts.len())
            .filter_map(|m| match (&self.motions[m], self.cands[m].first()) {
                (&JointMotion::Keyed { axis, loc, angle }, _) => Some((
                    m,
                    JointWay::Turned {
                        axis,
                        origin: solved(m, loc),
                        angle,
                    },
                )),
                (_, Some(way)) if self.slid[m] => Some((
                    m,
                    JointWay::Parked {
                        travel: way.retraction,
                    },
                )),
                _ => None,
            })
            .collect()
    }

    /// The direction member `m` leaves its seat in along candidate slot `k`: an L-shaped
    /// withdrawal's first leg, else its axis.
    fn first_leg(&self, (m, k): (usize, usize)) -> [f64; 3] {
        let c = self.cands[m][k];
        c.pre.map_or(c.axis, |(a, _)| a)
    }
}

/// One straight withdrawal a member may take: the unit `axis` it leaves along and how far
/// (`retraction`, mm — the whole assembly's extent along the axis + the margin, or a lock
/// collar's slide travel).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Candidate {
    axis: [f64; 3],
    retraction: f64,
    /// An L-SHAPED withdrawal's first leg (mechanism designs): first along this unit axis
    /// by this length (out of what the part sits in — a screw out of its thread and bores),
    /// then along `axis` out of the assembly.
    pre: Option<([f64; 3], f64)>,
}

/// The samples of the [`near_seat`] sweep: the first step of a withdrawal resampled eight
/// times finer.
const NEAR_SEAT_SAMPLES: usize = 9;

/// The NEAR-SEAT sweep of a both-ways withdrawal of `retraction` mm: `(travel, samples)` —
/// the main sweep's FIRST step (seat → first retracted sample) at [`NEAR_SEAT_SAMPLES`].
/// A direction pointing INTO a body the member touches at its seat (the reverse of a glue
/// line) collides from the first instant; the main sweep's next sample is up to
/// [`MAX_SAMPLE_STEP_MM`] away, which a thin pair (combined thickness under the step) would
/// tunnel through. The refinement catches it down to an eighth of the step.
fn near_seat(retraction: f64) -> (f64, usize) {
    let samples = sample_count(retraction);
    (retraction / (samples.max(2) - 1) as f64, NEAR_SEAT_SAMPLES)
}

/// The free joint motions of the present rigid clusters: `(cluster members, the
/// connector, its world axis, the largest move allowed along it)`. A cluster qualifies when
/// every connector joining it to a present part outside it is ONE `rest` (the cluster is the
/// resting side: it may be lifted along the support's `+Z`) or `slide` / `rail` connectors
/// sharing one axis (the cluster is the carriage: it may travel within the range).
///
/// A carriage's travel is what is LEFT of its range: the solved pose's coordinate plus how
/// far the maneuvers already `applied` (in the search so far) moved it along the joint axis
/// relative to its guide — repeated maneuvers never push it past an end of its range.
fn free_moves(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    present: &[bool],
    clusters: &[usize],
    applied: &[Maneuver],
) -> Vec<(Vec<usize>, usize, [f64; 3], f64)> {
    let n = graph.parts.len();
    let mut out = Vec::new();
    let mut seen: Vec<usize> = Vec::new();
    let values = crate::mechanism::joint_values(design, graph, solved);
    // How far the applied maneuvers moved the parts of `of` along `z` (all of a rigid
    // cluster moves together: any of its members tells).
    let moved_along = |of: &[usize], z: [f64; 3]| -> f64 {
        applied
            .iter()
            .filter(|mv| mv.members.iter().any(|x| of.contains(x)))
            .map(|mv| (mv.axis[0] * z[0] + mv.axis[1] * z[1] + mv.axis[2] * z[2]) * mv.distance)
            .sum()
    };
    for m in 1..n {
        if !present[m] || seen.contains(&clusters[m]) || clusters[m] == clusters[0] {
            continue;
        }
        seen.push(clusters[m]);
        let members: Vec<usize> = (0..n)
            .filter(|&x| present[x] && clusters[x] == clusters[m])
            .collect();
        let mut joint: Option<(usize, [f64; 3], f64, f64)> = None; // (connector, axis, lo, hi)
        let mut ok = true;
        for e in graph
            .edges
            .iter()
            .filter(|e| members.contains(&e.a) != members.contains(&e.b))
        {
            let other = if members.contains(&e.a) { e.b } else { e.a };
            if !present[other] {
                continue;
            }
            let Some(conn) = design.connectors.get(e.connector) else {
                ok = false;
                break;
            };
            let cluster_is_b = members.contains(&e.b);
            let Some(w) =
                crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)
            else {
                ok = false;
                break;
            };
            let z = w.z_axis();
            let (lo, hi) = match conn.kind {
                ConnectorKind::Rest { .. } if cluster_is_b => (0.0, 60.0),
                ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint } if cluster_is_b => {
                    let solved_q = values
                        .get(joint)
                        .cloned()
                        .flatten()
                        .and_then(|v| v.first().copied())
                        .unwrap_or(0.0);
                    // Where the carriage is now: earlier maneuvers moved it (or its guide).
                    let q = solved_q + moved_along(&members, z) - moved_along(&[other], z);
                    match design.mech_joints.get(joint).and_then(|s| s.range) {
                        Some((a, b)) => (a - q, b - q),
                        None => (0.0, 0.0),
                    }
                }
                _ => {
                    ok = false;
                    break;
                }
            };
            match joint {
                None => joint = Some((e.connector, z, lo, hi)),
                Some((c, z0, l0, h0)) => {
                    let dot = z0[0] * z[0] + z0[1] * z[1] + z0[2] * z[2];
                    let same_kind = design.connectors[c].kind.name() == conn.kind.name();
                    if !(dot > 1.0 - 1e-9 && same_kind && conn.kind.name() != "rest") {
                        ok = false;
                        break;
                    }
                    joint = Some((c, z0, l0.max(lo), h0.min(hi)));
                }
            }
        }
        if !ok {
            continue;
        }
        let Some((c, z, lo, hi)) = joint else {
            // Joined to nothing present any more (its partners are out): it can be moved
            // by hand in any direction, as far as it is clear. `usize::MAX` marks it.
            for w in WORLD {
                out.push((members.clone(), usize::MAX, w, 60.0));
            }
            continue;
        };
        if hi > 1e-6 {
            out.push((members.clone(), c, z, hi));
        }
        if lo < -1e-6 {
            out.push((members, c, [-z[0], -z[1], -z[2]], -lo));
        }
    }
    out
}

/// The largest clear move (≤ `cap`, from a fixed ladder) of `members` along `axis`
/// against every other present part (box-gated sweeps); `0` when even the first rung
/// collides.
fn clear_travel(
    backend: &mut impl GeometryBackend,
    geom: &LocatedGeom<'_>,
    present: &[bool],
    members: &[usize],
    axis: [f64; 3],
    cap: f64,
) -> f64 {
    // A clear sweep to `d` proves every shorter move clear too: test the cap first, then
    // bisect the ladder (a handful of sweeps, not one per rung).
    if cap <= 0.0 {
        return 0.0;
    }
    if move_is_clear(backend, geom, present, members, axis, cap) {
        return cap;
    }
    let rungs: Vec<f64> = MOVE_LADDER
        .iter()
        .copied()
        .filter(|&d| d < cap - 1e-9)
        .collect();
    let (mut lo, mut hi) = (0usize, rungs.len()); // rungs[..lo] clear, rungs[hi..] not
    while lo < hi {
        let mid = (lo + hi) / 2;
        if move_is_clear(backend, geom, present, members, axis, rungs[mid]) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if lo == 0 {
        0.0
    } else {
        rungs[lo - 1]
    }
}

/// `DATUM_INSERTION_DEBUG=1`: why each part of a stalled pass is stuck, and the maneuvers
/// tried and applied, on stderr (never the report).
fn insertion_debug() -> bool {
    std::env::var("DATUM_INSERTION_DEBUG").is_ok_and(|v| v == "1")
}

/// (Debug) every candidate withdrawal of `m` with ALL the present parts that block it.
fn debug_blockers(
    backend: &mut impl GeometryBackend,
    geom: &LocatedGeom<'_>,
    present: &[bool],
    m: usize,
) -> String {
    let r = |a: [f64; 3]| a.map(|x| (x * 100.0).round() / 100.0);
    let mv = geom.mover(backend, m);
    let mut why = Vec::new();
    for k in 0..geom.cands[m].len() {
        let c = geom.cands[m][k];
        let there = geom.without(m, present);
        let mut blockers: Vec<usize> = (0..there.len())
            .filter(|&o| there[o])
            .filter(|&o| geom.pair_pruned(backend, &mv, m, k, o) != Status::Pass)
            .collect();
        for r in geom.along(m, present) {
            let mv = geom.mover_along(backend, r, m);
            blockers.extend((0..there.len()).filter(|&o| {
                let sweeps = geom.specs_along(&mv, r, (m, k), o).sweeps;
                there[o] && geom.sweeps_until_fail(backend, &sweeps) != Status::Pass
            }));
        }
        blockers.sort_unstable();
        blockers.dedup();
        why.push(format!(
            "{:?}{} → {}",
            r(c.axis),
            c.pre
                .map(|(a, l)| format!(" after {l:.1}mm along {:?}", r(a)))
                .unwrap_or_default(),
            if blockers.is_empty() {
                "clear".into()
            } else {
                member_list(&blockers)
            }
        ));
    }
    why.join("; ")
}

/// The rungs a maneuver tries (mm).
const MOVE_LADDER: [f64; 14] = [
    0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0, 48.0,
];

fn move_is_clear(
    backend: &mut impl GeometryBackend,
    geom: &LocatedGeom<'_>,
    present: &[bool],
    members: &[usize],
    axis: [f64; 3],
    d: f64,
) -> bool {
    let moving = geom.with_hardware(members, present);
    for &c in &moving {
        for (o, &here) in present.iter().enumerate() {
            if !here || moving.contains(&o) {
                continue;
            }
            let st = sweep_pair(
                backend,
                geom.handles[c],
                geom.sboxes[c].as_ref(),
                axis,
                d,
                sample_count(d),
                geom.handles[o],
                geom.sboxes[o].as_ref(),
                false,
                PRESS_FIT_ALLOWANCE,
            );
            if st != Status::Pass {
                return false;
            }
        }
    }
    true
}

/// Move a cluster's handles, boxes (and its hole parts' zone cuts) by `mv` and refresh
/// every candidate's retraction (they span the whole assembly's extent) — of every member,
/// a single-axis one (a snap / keyed joint, a `+Z` drop) as much as a both-ways one, so its
/// withdrawal still reaches past a cluster moved beyond the old extent; only a lock
/// collar's slide travel stays as it is.
///
/// Every body the sweeps judge in place of a member moves with that member: a snap
/// partner carved for its mover (the joint's `carved_partner`, an extra snap's partner) with
/// the partner, a member carved for itself (`carved_self`) with the member, and a keyed
/// joint's turn centre with its member — never a stale body at the pose before the move.
///
/// All or nothing: every solid is located first, and only when each one moved are the
/// handles and boxes replaced. A solid the backend cannot locate is an error and `geom`
/// is left as it was — a moved box over an unmoved solid would let the box gate and the
/// kernel judge two different poses.
fn apply_move(
    backend: &mut impl GeometryBackend,
    geom: &mut LocatedGeom<'_>,
    mv: &Maneuver,
) -> GeometryResult<()> {
    let t = [
        mv.axis[0] * mv.distance,
        mv.axis[1] * mv.distance,
        mv.axis[2] * mv.distance,
    ];
    // What is fastened between the cluster's own members goes with them.
    let everything = vec![true; geom.handles.len()];
    let bodies = geom.with_hardware(&mv.members, &everything);
    // A location move (shared geometry, no copy): the same solid, moved.
    let mut handles: Vec<(usize, Handle)> = Vec::with_capacity(bodies.len());
    let mut cuts: Vec<(usize, Handle, Option<Handle>)> = Vec::new();
    let mut fittings = Vec::new();
    for &m in &bodies {
        let h = *geom.handles.get(m).ok_or_else(|| {
            GeometryError::new(format!(
                "the maneuver moves member #{m}, which has no solid"
            ))
        })?;
        handles.push((m, backend.locate(h, [0.0; 3], 0.0, t)?));
        if let Some(item) = geom.moved_item(backend, m, t)? {
            fittings.push((m, item));
        }
        for (i, sc) in geom
            .screw_cuts
            .iter()
            .enumerate()
            .filter(|(_, sc)| sc.hole == m)
        {
            let out = backend.locate(sc.out.0, [0.0; 3], 0.0, t)?;
            let deeper = match sc.deeper {
                Some((h, _)) if h == sc.out.0 => Some(out),
                Some((h, _)) => Some(backend.locate(h, [0.0; 3], 0.0, t)?),
                None => None,
            };
            cuts.push((i, out, deeper));
        }
    }
    let moves = |m: usize| bodies.contains(&m);
    // The carved bodies: `(member, its joint's carved partner, its joint's carved self)`
    // relocated, `(member, extra partner slot, relocated)`, `(member, relocated carved self)`.
    let mut snaps: Vec<(usize, Option<Handle>, Option<Handle>)> = Vec::new();
    let mut partners: Vec<(usize, usize, Handle)> = Vec::new();
    let mut selves: Vec<(usize, Handle)> = Vec::new();
    for x in 0..geom.motions.len() {
        if let JointMotion::Snap {
            partner,
            carved_partner,
            carved_self,
        } = geom.motions[x]
        {
            let mut relocate =
                |h: Option<Handle>, follows: usize| -> GeometryResult<Option<Handle>> {
                    match h {
                        Some(h) if moves(follows) => backend.locate(h, [0.0; 3], 0.0, t).map(Some),
                        other => Ok(other),
                    }
                };
            let cp = relocate(carved_partner, partner)?;
            let cs = relocate(carved_self, x)?;
            if (cp, cs) != (carved_partner, carved_self) {
                snaps.push((x, cp, cs));
            }
        }
        let Some(e) = geom.extra.get(x) else { continue };
        for (i, (p, h, _)) in e.partners.iter().enumerate() {
            if moves(*p) {
                partners.push((x, i, backend.locate(*h, [0.0; 3], 0.0, t)?));
            }
        }
        if let (Some(h), true) = (e.carved_self, moves(x)) {
            selves.push((x, backend.locate(h, [0.0; 3], 0.0, t)?));
        }
    }
    let shift = |b: &mut BBox| {
        for k in 0..3 {
            b.min[k] += t[k];
            b.max[k] += t[k];
        }
    };
    for (m, h) in handles {
        geom.handles[m] = h;
        shift(&mut geom.boxes[m]);
        geom.sboxes[m] = trusted_box(&geom.boxes[m]);
    }
    for (h, item) in fittings {
        geom.items[h - geom.graph.parts.len()] = Some(item);
    }
    for (i, out, deeper) in cuts {
        let sc = &mut geom.screw_cuts[i];
        sc.out.0 = out;
        if let Some(bx) = sc.out.1.as_mut() {
            shift(bx);
        }
        if let (Some(d), Some(h)) = (sc.deeper.as_mut(), deeper) {
            d.0 = h;
            if let Some(bx) = d.1.as_mut() {
                shift(bx);
            }
        }
    }
    for (x, cp, cs) in snaps {
        if let JointMotion::Snap {
            carved_partner,
            carved_self,
            ..
        } = &mut geom.motions[x]
        {
            *carved_partner = cp;
            *carved_self = cs;
        }
    }
    for (x, i, h) in partners {
        let slot = &mut geom.extra[x].partners[i];
        slot.1 = h;
        if let Some(bx) = slot.2.as_mut() {
            shift(bx);
        }
    }
    for (x, h) in selves {
        geom.extra[x].carved_self = Some(h);
    }
    for &m in &mv.members {
        if let Some(JointMotion::Keyed { loc, .. }) = geom.motions.get_mut(m) {
            for (l, d) in loc.iter_mut().zip(t) {
                *l += d;
            }
        }
    }
    let project = |b: &BBox, d: [f64; 3]| -> (f64, f64) {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &x in &[b.min[0], b.max[0]] {
            for &y in &[b.min[1], b.max[1]] {
                for &z in &[b.min[2], b.max[2]] {
                    let p = x * d[0] + y * d[1] + z * d[2];
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
        }
        (lo, hi)
    };
    let boxes = geom.boxes.clone();
    let reach = geom.aboard.reach(&boxes);
    for (m, cands) in geom.cands.iter_mut().enumerate() {
        if geom.slid.get(m).copied().unwrap_or(false) {
            continue;
        }
        for c in cands.iter_mut() {
            let b = match c.pre {
                Some((a, l)) => shifted_box(&reach[m], a, l),
                None => reach[m],
            };
            let (lo, _) = project(&b, c.axis);
            let far = boxes
                .iter()
                .map(|b| project(b, c.axis).1)
                .fold(f64::NEG_INFINITY, f64::max);
            c.retraction = (far - lo).max(0.0) + RETRACTION_MARGIN_MM;
        }
    }
    Ok(())
}

/// Whether something among `test` can be taken out with the geometry `geom`, its hardware
/// first (its own memo: the trial must not pollute the search's).
///
/// `known`: the stalled geometry the trial was moved from and the verdicts known THERE
/// (the pruned search's memos, plus what earlier trials judged of it). A pair's verdict
/// depends on its two members and the candidate alone (rule 1 of the pruned search), so
/// the verdict of a pair of two members the trial did not move, along a candidate it did
/// not change, is the same at the stall and in every such trial — the rule that keeps it
/// after an applied maneuver. Such verdicts seed the trial, and the ones the trial judged
/// are added to `known`; only the pairs a trial moved are judged again.
fn some_withdrawable(
    backend: &mut impl GeometryBackend,
    geom: &LocatedGeom<'_>,
    known: Option<(&LocatedGeom<'_>, &std::cell::RefCell<Vec<PairMemo>>)>,
    present: &[bool],
    test: &[usize],
) -> bool {
    let n = present.len();
    let mut judge = Judge::new(geom, OrderSearch::Pruned);
    // The members the trial left where they were at the stall.
    let unmoved: Vec<bool> = match known {
        Some((stall, _)) => (0..n)
            .map(|o| stall.handles.get(o) == geom.handles.get(o))
            .collect(),
        None => Vec::new(),
    };
    // Copy every known cell of an unchanged pair (two unmoved members, the candidate as at
    // the stall) from `from` into `to`.
    let carry = |from: &[PairMemo], to: &mut [PairMemo]| {
        let Some((stall, _)) = known else { return };
        for (k, (src, dst)) in from.iter().zip(to.iter_mut()).enumerate() {
            // (A row of what goes along is about the ways of its part.)
            let same_way = |m: usize| {
                let lead = geom.aboard.part(m).unwrap_or(m);
                stall.cands[lead].get(k) == geom.cands[lead].get(k)
            };
            for m in (0..n).filter(|&m| unmoved[m] && same_way(m)) {
                for o in (0..n).filter(|&o| unmoved[o]) {
                    if let Some(st) = src.get(m, o) {
                        dst.set(m, o, st);
                    }
                }
            }
        }
    };
    if let (Some((_, known)), Some(p)) = (known, &mut judge.pruned) {
        carry(&known.borrow(), &mut p.memos);
    }
    let frees = test
        .iter()
        .any(|&m| present[m] && judge.leave(geom, backend, m, present).status == Status::Pass);
    if let (Some((_, known)), Some(p)) = (known, &judge.pruned) {
        carry(&p.memos, &mut known.borrow_mut());
    }
    frees
}

/// The members a trial maneuver (`trial`, moved from the stalled `stall`) may free, in the
/// order they are tried: the moved cluster's own `members` first, then every other present
/// member in ascending order that the move can matter to.
///
/// At a stall every remaining member was judged stuck on every candidate. A pair's verdict
/// depends on its two members and the candidate alone, so a member none of whose candidate
/// sweeps comes near the ORIGINAL box of a moved member was not blocked by it and stays
/// stuck — the move took nothing out of its way. Kept whenever that cannot be shown: a
/// changed candidate, a joint motion or snap of its own, an untrusted box. Hardware counts
/// like a member, but for the pieces that could leave anyway (`idle`).
fn maneuver_tests(
    stall: &LocatedGeom<'_>,
    trial: &LocatedGeom<'_>,
    present: &[bool],
    members: &[usize],
    idle: &[usize],
) -> Vec<usize> {
    let n = present.len();
    let moved: Vec<usize> = (0..n)
        .filter(|&o| stall.handles.get(o) != trial.handles.get(o))
        .collect();
    let reach = stall.aboard.reach(&stall.boxes);
    let union = |a: &BBox, b: &BBox| BBox {
        min: std::array::from_fn(|k| a.min[k].min(b.min[k])),
        max: std::array::from_fn(|k| a.max[k].max(b.max[k])),
    };
    let near = |a: &BBox, b: &BBox| {
        let margin = PREFILTER_MARGIN_MM + 1.0;
        (0..3).all(|k| a.min[k] - margin <= b.max[k] && b.min[k] - margin <= a.max[k])
    };
    let mut out: Vec<usize> = members.to_vec();
    for m in 1..n {
        if !present[m] || members.contains(&m) || idle.contains(&m) || stall.aboard.goes_along(m) {
            continue;
        }
        let e = &stall.extra[m];
        let plain = matches!(stall.motions[m], JointMotion::Straight)
            && e.partners.is_empty()
            && e.carved_self.is_none()
            && !e.unbuilt
            && e.press.is_empty()
            && e.locked_by.is_empty()
            && stall.cands.get(m) == trial.cands.get(m);
        let load = stall.aboard.on(m);
        let trusted = load.iter().all(|&r| stall.sboxes[r].is_some());
        let matters = match stall.sboxes[m].map(|_| reach[m]) {
            Some(b) if plain && trusted => stall.cands[m].iter().any(|c| {
                let swept = match c.pre {
                    Some((a, l)) => {
                        let corner = shifted_box(&b, a, l);
                        union(
                            &union(&b, &corner),
                            &shifted_box(&corner, c.axis, c.retraction),
                        )
                    }
                    None => union(&b, &shifted_box(&b, c.axis, c.retraction)),
                };
                moved
                    .iter()
                    .any(|&o| stall.sboxes[o].is_none_or(|ob| near(&swept, &ob)))
            }),
            _ => true,
        };
        if matters {
            out.push(m);
        }
    }
    out
}

/// The MANEUVER search (see the call site): the smallest clear move of one free cluster
/// after which some remaining part comes out — one of its members, or any other present
/// part the move took something out of the way of ([`maneuver_tests`]: raising a carriage
/// frees the part under it); else a slide's carriage moved to the end of its clear travel
/// first, then such a move. Deterministic (cluster order, ladder order, member order).
///
/// `Err` (why) when none was found but some trial move could not be applied by the
/// backend: then "no maneuver" is not certain (the caller reports the order
/// indeterminate, never a confident "no order").
#[allow(clippy::too_many_arguments)]
fn find_maneuver(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    geom: &LocatedGeom<'_>,
    known: Option<&[PairMemo]>,
    present: &[bool],
    clusters: &[usize],
    applied: &[Maneuver],
    hint: Option<([f64; 3], f64)>,
) -> Result<Option<Vec<Maneuver>>, String> {
    // The verdicts known at the stall — the search's, then the trials' (see
    // [`some_withdrawable`]); a copy: the trials never write to the search's memos.
    let known = known.map(|memos| std::cell::RefCell::new(memos.to_vec()));
    let known = known.as_ref().map(|memos| (geom, memos));
    // (What is aboard a cluster moves with it, and may be what joins it to others.)
    let mut loaded = applied.to_vec();
    for mv in &mut loaded {
        mv.members = geom.with_load(&mv.members);
    }
    let mut moves = free_moves(design, graph, solved, present, clusters, &loaded);
    for (members, ..) in &mut moves {
        members.retain(|&m| !geom.aboard.goes_along(m));
    }
    moves.retain(|(members, ..)| !geom.tied_down(members, present));
    if moves.is_empty() {
        return Ok(None);
    }
    // The hardware that could come out here already: a move that lets it frees nothing.
    let mut judge = Judge::new(geom, OrderSearch::Pruned);
    let idle: Vec<usize> = geom
        .hardware()
        .filter(|&h| present[h] && judge.status(geom, backend, h, present) == Status::Pass)
        .collect();
    // The first trial move the backend could not apply (never half applied: that trial
    // is skipped, and an empty result is then not certain).
    let unapplied: std::cell::RefCell<Option<String>> = std::cell::RefCell::new(None);
    let applied = |backend: &mut _, trial: &mut LocatedGeom<'_>, mv: &Maneuver| -> bool {
        match apply_move(backend, trial, mv) {
            Ok(()) => true,
            Err(e) => {
                unapplied.borrow_mut().get_or_insert_with(|| {
                    format!(
                        "moving {} by {:.1}mm failed: {}",
                        member_list(&mv.members),
                        mv.distance,
                        e.message
                    )
                });
                false
            }
        }
    };
    // The move that worked last time (one of sixteen identical boards): the same direction
    // and distance first, for every cluster that can take it.
    if let Some((ha, hd)) = hint {
        for (members, c, axis, cap) in &moves {
            let dot = ha[0] * axis[0] + ha[1] * axis[1] + ha[2] * axis[2];
            if dot < 1.0 - 1e-9 || hd > *cap + 1e-9 {
                continue;
            }
            if !move_is_clear(backend, geom, present, members, *axis, hd) {
                continue;
            }
            let mv = Maneuver {
                members: members.clone(),
                axis: *axis,
                distance: hd,
                after_removed: 0,
                connector: *c,
            };
            let mut trial = geom.clone();
            if applied(backend, &mut trial, &mv)
                && some_withdrawable(
                    backend,
                    &trial,
                    known,
                    present,
                    &maneuver_tests(geom, &trial, present, members, &idle),
                )
            {
                return Ok(Some(vec![mv]));
            }
        }
    }
    // Lifting first (a hung part lifted off its rest, a carriage raised): the common
    // maneuver; then the rest in their (deterministic) order.
    moves.sort_by_key(|(_, _, axis, _)| if axis[2] > 0.5 { 0 } else { 1 });
    let mk = |members: &[usize], c: usize, axis: [f64; 3], d: f64| Maneuver {
        members: members.to_vec(),
        axis,
        distance: d,
        after_removed: 0,
        connector: c,
    };
    // One move: test the cluster's whole clear travel first (no unlock there — none
    // anywhere below, as a rule of thumb that only costs a missed shorter path), then the
    // smallest rung that unlocks.
    let try_single = |backend: &mut _, g: &LocatedGeom<'_>| -> Option<Maneuver> {
        for (members, c, axis, cap) in &moves {
            let reach = clear_travel(backend, g, present, members, *axis, *cap);
            if reach <= 0.0 {
                continue;
            }
            let unlocks = |backend: &mut _, d: f64| {
                let mv = mk(members, *c, *axis, d);
                let mut trial = g.clone();
                applied(backend, &mut trial, &mv)
                    && some_withdrawable(
                        backend,
                        &trial,
                        known,
                        present,
                        &maneuver_tests(geom, &trial, present, members, &idle),
                    )
            };
            let frees = unlocks(backend, reach);
            if insertion_debug() {
                eprintln!(
                    "[insertion-debug]   try {} along {:?}: clear {:.1} of {:.1}mm, {}",
                    member_list(members),
                    axis.map(|x| (x * 100.0).round() / 100.0),
                    reach,
                    cap,
                    if frees {
                        "frees a part"
                    } else {
                        "frees nothing"
                    }
                );
                if !frees {
                    let mut trial = g.clone();
                    if let Err(e) = apply_move(backend, &mut trial, &mk(members, *c, *axis, reach))
                    {
                        eprintln!(
                            "[insertion-debug]     the move could not be applied: {}",
                            e.message
                        );
                    }
                    for &m in members {
                        eprintln!(
                            "[insertion-debug]     moved #{m}: {}",
                            debug_blockers(backend, &trial, present, m)
                        );
                    }
                }
            }
            if !frees {
                continue;
            }
            for &d in MOVE_LADDER.iter() {
                if d >= reach - 1e-9 {
                    break;
                }
                if unlocks(backend, d) {
                    return Some(mk(members, *c, *axis, d));
                }
            }
            return Some(mk(members, *c, *axis, reach));
        }
        None
    };
    if let Some(mv) = try_single(backend, geom) {
        return Ok(Some(vec![mv]));
    }
    // A slide's carriage (or a part joined to nothing any more) to the end of its clear
    // travel, then one move.
    for (members, c, axis, cap) in &moves {
        let is_slide = *c == usize::MAX
            || matches!(
                design.connectors.get(*c).map(|x| x.kind),
                Some(ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. })
            );
        // The first of two moves makes room by RAISING a carriage / a free part.
        if !is_slide || axis[2] < 0.5 {
            continue;
        }
        let reach = clear_travel(backend, geom, present, members, *axis, *cap);
        if reach <= 0.0 {
            continue;
        }
        let first = mk(members, *c, *axis, reach);
        let mut g = geom.clone();
        if !applied(backend, &mut g, &first) {
            continue;
        }
        if let Some(second) = try_single(backend, &g) {
            if second.members != first.members {
                return Ok(Some(vec![first, second]));
            }
        }
    }
    match unapplied.into_inner() {
        Some(why) => Err(why),
        None => Ok(None),
    }
}

/// The connector kinds a member may be withdrawn along in EITHER direction: straight mates
/// with no assembly motion of their own (the frames coincide; which operand is written
/// first does not move either part). A retained joint (its partner's carved snap / keyed
/// turn has one direction), a lock collar, a ride link, a bayonet (its twist is not swept)
/// and a gear mesh (never located) are not.
fn both_ways_kind(kind: ConnectorKind) -> bool {
    matches!(
        kind,
        ConnectorKind::Coaxial
            | ConnectorKind::FaceMate
            | ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::Glued
            | ConnectorKind::Nested
            | ConnectorKind::PanelMount
            | ConnectorKind::Screw { .. }
            | ConnectorKind::Pivot { .. }
            | ConnectorKind::Slide { .. }
            | ConnectorKind::Rail { .. }
            | ConnectorKind::Rest { .. }
            | ConnectorKind::Attach
            | ConnectorKind::Dovetail { .. }
    )
}

/// Whether a connector of `kind` also lets its part leave SIDEWAYS (the frame's `±X`,
/// `±Y`): a hub whose pin is out slides off its pivot across the axis; a part set down
/// may be lifted off or slid off its support.
fn sideways_kind(kind: ConnectorKind) -> bool {
    matches!(
        kind,
        ConnectorKind::Pivot { .. } | ConnectorKind::Rest { .. }
    )
}

/// The straight withdrawal directions of member `m` when EVERY connector it takes part in
/// is a located [`both_ways_kind`]: `±` the world mate axis of each (deduplicated), in a
/// CANONICAL order — the direction pointing furthest away from its connector partners
/// first (box centres; a heuristic that only orders the work, every direction is swept),
/// ties by the axis components. Independent of the connectors' operand order (the two
/// frames coincide, so both sides see one axis) and of their declaration order (every
/// connector contributes; a near-duplicate axis keeps its lexicographically larger form).
/// `None` keeps `m` on its one parent axis: no connector, a connector of another kind, an
/// un-located one, or a frame that cannot be derived (`E0364`).
fn both_ways_axes(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    boxes: &[BBox],
    m: usize,
) -> Option<Vec<[f64; 3]>> {
    let centre = |b: &BBox| -> [f64; 3] { std::array::from_fn(|k| 0.5 * (b.min[k] + b.max[k])) };
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let lex = |a: &[f64; 3], b: &[f64; 3]| {
        a[0].total_cmp(&b[0])
            .then(a[1].total_cmp(&b[1]))
            .then(a[2].total_cmp(&b[2]))
    };
    let mc = centre(boxes.get(m)?);
    // (direction, away score)
    let mut dirs: Vec<([f64; 3], f64)> = Vec::new();
    for e in graph.edges.iter().filter(|e| e.a == m || e.b == m) {
        let conn = design.connectors.get(e.connector)?;
        if !(both_ways_kind(conn.kind) && crate::assembly::connector_is_located(design, conn)) {
            return None;
        }
        let (iface, partner) = if e.b == m {
            (conn.b, e.a)
        } else {
            (conn.a, e.b)
        };
        let w = crate::assembly::world_interface_frame(design, graph, solved, iface, m)?;
        let z = w.z_axis();
        if !z.iter().all(|x| x.is_finite()) {
            return None;
        }
        let pc = centre(boxes.get(partner)?);
        let mut axes = vec![z];
        if sideways_kind(conn.kind) {
            axes.push([w.rot[0][0], w.rot[1][0], w.rot[2][0]]);
            axes.push([w.rot[0][1], w.rot[1][1], w.rot[2][1]]);
        }
        for d in axes
            .into_iter()
            .filter(|a| a.iter().all(|x| x.is_finite()))
            .flat_map(|a| [a, [-a[0], -a[1], -a[2]]])
        {
            let score = dot(mc, d) - dot(pc, d);
            match dirs.iter_mut().find(|(x, _)| dot(*x, d) >= 1.0 - 1e-9) {
                Some((x, s)) => {
                    if lex(&d, x).is_gt() {
                        *x = d;
                    }
                    *s = s.max(score);
                }
                None => dirs.push((d, score)),
            }
        }
    }
    if dirs.is_empty() {
        return None;
    }
    dirs.sort_by(|(a, sa), (b, sb)| sb.total_cmp(sa).then_with(|| lex(b, a)));
    Some(dirs.into_iter().map(|(d, _)| d).collect())
}

/// The BEST of several candidate verdicts (`Pass` < `Indeterminate` < `Fail`): a member is
/// removable when ANY of its withdrawals is certified clear.
fn better(a: Status, b: Status) -> Status {
    match (a, b) {
        (Status::Pass, _) | (_, Status::Pass) => Status::Pass,
        (Status::Indeterminate, _) | (_, Status::Indeterminate) => Status::Indeterminate,
        _ => Status::Fail,
    }
}

/// How the pruned located search moves member `m` (built once per member, lazily): the
/// body swept along the withdrawal axis and its conservative box, a member-level taint,
/// the keyed turn to sweep first, and the snap partner's carved static.
#[derive(Clone, Copy, Debug)]
struct Mover {
    moving: Handle,
    bbox: Option<BBox>,
    taint: bool,
    twist: Option<Twist>,
    carved_partner: Option<(usize, Handle, Option<BBox>)>,
}

/// A keyed joint's assembly turn: `angle` about `axis` through `loc`, sampled at the
/// angular `step`.
#[derive(Clone, Copy, Debug)]
struct Twist {
    axis: [f64; 3],
    loc: [f64; 3],
    angle: f64,
    step: f64,
}

impl LocatedGeom<'_> {
    /// Member `m`'s withdrawal verdict against every present member — the EXHAUSTIVE
    /// reference: the [`better`] of its candidates' verdicts (the first certified clear
    /// one decides), each the original per-pass computation.
    fn status_exhaustive(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        present: &[bool],
    ) -> Status {
        let mut best = Status::Fail;
        for k in 0..self.cands[m].len() {
            best = better(best, self.status_exhaustive_along(backend, m, k, present));
            if best == Status::Pass {
                break;
            }
        }
        best
    }

    /// Member `m`'s verdict along its candidate `k` — the original per-pass computation:
    /// the keyed turn against all present statics, then one sweep against all of them (and
    /// a both-ways member's [`near_seat`] sweep), and what goes along with it ([`aboard`]).
    fn status_exhaustive_along(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        k: usize,
        present: &[bool],
    ) -> Status {
        let own = self.status_exhaustive_alone(backend, m, k, &self.to_pass(m, present));
        if own == Status::Fail {
            return own;
        }
        let turns = match self.aboard.turns(m, present) {
            true => Status::Indeterminate,
            false => Status::Pass,
        };
        let load = self.status_of_the_load_exhaustive(backend, (m, k), present);
        worst(own, worst(turns, load))
    }

    /// [`Self::status_exhaustive_along`] of the member alone.
    fn status_exhaustive_alone(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        k: usize,
        present: &[bool],
    ) -> Status {
        if self.item(m).is_some() {
            return if self.on_its_thread(m, k, present) {
                Status::Fail
            } else {
                self.item_exhaustive_along(backend, m, k, present)
            };
        }
        let Candidate {
            axis: d,
            retraction,
            pre,
        } = self.cands[m][k];
        // The reference search sweeps straight withdrawals only.
        if pre.is_some() {
            return Status::Fail;
        }
        let mut statics = Vec::new();
        let mut excused = Vec::new();
        // A hole part withdrawn from its own (seated) screw carries its thread zone along:
        // those pairs are swept with the cut hole part as the mover ([`Self::moving_of`]).
        let mut own_screws: Vec<(Handle, Handle, bool)> = Vec::new();
        let mut moving = self.handles[m];
        for (o, &here) in present.iter().enumerate() {
            if o != m && here {
                // A printed screw's hole part with the thread zone cut for the way the screw
                // leaves ([`Self::static_of`]): the engaged thread is no collision.
                let h = match &self.motions[m] {
                    JointMotion::Snap {
                        partner,
                        carved_partner: Some(c),
                        ..
                    } if *partner == o => *c,
                    _ => self
                        .threaded(o, m)
                        .or_else(|| self.hole_cut(o, m, d))
                        .or_else(|| self.extra[m].partner(o))
                        .map(|(c, _)| c)
                        .unwrap_or(self.handles[o]),
                };
                let ex = coaxially_mated(self.design, self.graph, m, o);
                if let Some((c, _)) = self.hole_cut(m, o, [-d[0], -d[1], -d[2]]) {
                    own_screws.push((c, h, ex));
                    continue;
                }
                statics.push(h);
                excused.push(ex);
            }
        }
        let mut pre = Status::Pass;
        if let Some(c) = self.extra[m].carved_self {
            moving = c;
        }
        if self.extra[m].unbuilt {
            pre = Status::Indeterminate;
        }
        match self.extra[m].press_status(present) {
            Status::Fail => return Status::Fail,
            Status::Indeterminate => pre = Status::Indeterminate,
            Status::Pass => {}
        }
        match &self.motions[m] {
            JointMotion::Snap {
                carved_self: Some(c),
                ..
            } => moving = *c,
            JointMotion::Snap {
                carved_partner: None,
                carved_self: None,
                ..
            } => pre = Status::Indeterminate,
            JointMotion::Keyed { axis, loc, angle } => {
                let r = crate::joint::reach_from(*loc, &self.boxes[m]).max(1.0);
                pre = conservative_twist_clearance(
                    backend,
                    moving,
                    &statics,
                    *axis,
                    *loc,
                    *angle,
                    JOINT_TWIST_SAFE_STEP_MM / r,
                );
                match rotate_about_axis(backend, moving, *axis, *loc, *angle) {
                    Ok(h) => moving = h,
                    Err(_) => pre = Status::Indeterminate,
                }
            }
            _ => {}
        }
        if pre == Status::Fail {
            return Status::Fail;
        }
        let mut swept = sweep_overlap_status(
            backend,
            moving,
            d,
            retraction,
            sample_count(retraction),
            &statics,
            &excused,
            false,
            PRESS_FIT_ALLOWANCE,
        );
        if self.both_ways[m] && swept != Status::Fail {
            let (travel, samples) = near_seat(retraction);
            swept = worst(
                swept,
                sweep_overlap_status(
                    backend,
                    moving,
                    d,
                    travel,
                    samples,
                    &statics,
                    &excused,
                    false,
                    PRESS_FIT_ALLOWANCE,
                ),
            );
        }
        for &(cut, h, ex) in &own_screws {
            if swept == Status::Fail {
                break;
            }
            swept = worst(
                swept,
                sweep_overlap_status(
                    backend,
                    cut,
                    d,
                    retraction,
                    sample_count(retraction),
                    &[h],
                    &[ex],
                    false,
                    PRESS_FIT_ALLOWANCE,
                ),
            );
            if self.both_ways[m] && swept != Status::Fail {
                let (travel, samples) = near_seat(retraction);
                swept = worst(
                    swept,
                    sweep_overlap_status(
                        backend,
                        cut,
                        d,
                        travel,
                        samples,
                        &[h],
                        &[ex],
                        false,
                        PRESS_FIT_ALLOWANCE,
                    ),
                );
            }
        }
        match (pre, swept) {
            (_, Status::Fail) => Status::Fail,
            (Status::Indeterminate, _) | (_, Status::Indeterminate) => Status::Indeterminate,
            _ => Status::Pass,
        }
    }

    /// The reference for a piece of hardware: the sweeps the pruned search judges
    /// ([`Self::pair_specs`]), each at every sample by the kernel.
    fn item_exhaustive_along(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        k: usize,
        present: &[bool],
    ) -> Status {
        let mv = self.mover(backend, m);
        let mut worst_yet = Status::Pass;
        for o in (0..present.len()).filter(|&o| o != m && present[o]) {
            let sweeps = self.pair_specs(&mv, m, k, o).sweeps;
            worst_yet = worst(worst_yet, self.every_sample(backend, &sweeps));
            if worst_yet == Status::Fail {
                break;
            }
        }
        worst_yet
    }

    /// Member `m`'s withdrawal verdict — the PRUNED search: the worst of `m`'s memoized,
    /// box-gated per-pair verdicts (each pair's keyed turn, then its sweep) and the
    /// member-level taint. Equal to [`Self::status_exhaustive`] (see the module docs).
    fn status_pruned(
        &self,
        backend: &mut impl GeometryBackend,
        memos: &mut [PairMemo],
        movers: &mut [Option<Mover>],
        pending: &mut PendingPairs,
        m: usize,
        all: &[bool],
    ) -> Status {
        let mv = match movers[m] {
            Some(mv) => mv,
            None => {
                let mv = self.mover(backend, m);
                movers[m] = Some(mv);
                mv
            }
        };
        // (What goes along with it is judged once its own body gets out.)
        let present = &self.to_pass(m, all)[..];
        // Every way of a bolt needs its tool in place: judged once, not again along each.
        let no_tool = |o| {
            self.tool_spec(m, o)
                .is_some_and(|spec| self.swept(backend, &spec) == Status::Fail)
        };
        if (0..present.len())
            .filter(|&o| o != m && present[o])
            .any(no_tool)
        {
            return Status::Fail;
        }
        // A simultaneous press over the hand-press limit blocks this withdrawal outright.
        let press = self.extra[m].press_status(present);
        if press == Status::Fail {
            return Status::Fail;
        }
        let turns = self.aboard.turns(m, all);
        let seed = if mv.taint || turns || press == Status::Indeterminate {
            Status::Indeterminate
        } else {
            Status::Pass
        };
        // The [`better`] of the candidates' verdicts, each memoized in its own slot; the
        // first certified clear candidate decides. The meshes judge a batch of slots' pairs
        // in parallel first ([`Self::prefill`]); the replay below then makes exactly the
        // reference's decisions in the reference's order.
        let mut best = Status::Fail;
        let kmax = self.cands[m].len().min(memos.len());
        let tier = self.diag_from.get(m).copied().unwrap_or(kmax).min(kmax);
        for k in 0..kmax {
            if let Some(batch) = tier_batch(k, tier) {
                self.prefill(
                    backend,
                    memos,
                    pending,
                    &mv,
                    m,
                    k..batch.end.min(kmax),
                    present,
                );
            }
            if self.on_its_thread(m, k, present) {
                continue;
            }
            let mut along = member_from_pairs(&mut memos[k], m, present, seed, |o| {
                self.pair_settled(backend, pending, &mv, m, k, o)
            });
            if along != Status::Fail {
                let load = self.status_of_the_load(backend, &mut memos[k], (m, k), all);
                along = worst(along, load);
            }
            best = better(best, along);
            if best == Status::Pass {
                break;
            }
        }
        best
    }

    /// The first candidate withdrawal of `m` that is certified clear (memo hits — the
    /// search just decided it).
    fn first_clear_pruned(
        &self,
        backend: &mut impl GeometryBackend,
        memos: &mut [PairMemo],
        movers: &mut [Option<Mover>],
        pending: &mut PendingPairs,
        m: usize,
        all: &[bool],
    ) -> Option<usize> {
        let mv = match movers[m] {
            Some(mv) => mv,
            None => {
                let mv = self.mover(backend, m);
                movers[m] = Some(mv);
                mv
            }
        };
        let present = &self.to_pass(m, all)[..];
        for (k, memo) in memos.iter_mut().enumerate().take(self.cands[m].len()) {
            if self.on_its_thread(m, k, present) {
                continue;
            }
            let st = member_from_pairs(memo, m, present, Status::Pass, |o| {
                self.pair_settled(backend, pending, &mv, m, k, o)
            });
            if st == Status::Pass
                && self.status_of_the_load(backend, memo, (m, k), all) == Status::Pass
            {
                return Some(k);
            }
        }
        None
    }

    /// [`Self::first_clear_pruned`] for the exhaustive reference search.
    fn first_clear_exhaustive(
        &self,
        backend: &mut impl GeometryBackend,
        m: usize,
        present: &[bool],
    ) -> Option<usize> {
        (0..self.cands[m].len())
            .find(|&k| self.status_exhaustive_along(backend, m, k, present) == Status::Pass)
    }

    /// How member `m` moves (see [`Mover`]) — the same case split as
    /// [`Self::status_exhaustive`].
    fn mover(&self, backend: &mut impl GeometryBackend, m: usize) -> Mover {
        let mut mv = Mover {
            moving: self.handles[m],
            bbox: self.sboxes[m],
            taint: false,
            twist: None,
            carved_partner: None,
        };
        if let Some(c) = self.extra[m].carved_self {
            mv.moving = c;
            mv.bbox = member_box(backend, c);
        }
        if self.extra[m].unbuilt {
            mv.taint = true;
        }
        match &self.motions[m] {
            JointMotion::Snap {
                carved_self: Some(c),
                ..
            } => {
                mv.moving = *c;
                mv.bbox = member_box(backend, *c);
            }
            JointMotion::Snap {
                carved_partner: None,
                carved_self: None,
                ..
            } => mv.taint = true,
            JointMotion::Keyed { axis, loc, angle } => {
                self.turn(backend, &mut mv, m, (*axis, *loc, *angle));
            }
            _ => {}
        }
        if let JointMotion::Snap {
            partner,
            carved_partner: Some(c),
            ..
        } = &self.motions[m]
        {
            mv.carved_partner = Some((*partner, *c, member_box(backend, *c)));
        }
        mv
    }

    /// `mv` of body `x` with a keyed joint's assembly turn about `axis` through `loc` first.
    fn turn(
        &self,
        backend: &mut impl GeometryBackend,
        mv: &mut Mover,
        x: usize,
        (axis, loc, angle): ([f64; 3], [f64; 3], f64),
    ) {
        let r = crate::joint::reach_from(loc, &self.boxes[x]).max(1.0);
        match rotate_about_axis(backend, self.handles[x], axis, loc, angle) {
            Ok(h) => {
                mv.moving = h;
                mv.bbox = member_box(backend, h)
                    .or_else(|| self.sboxes[x].and_then(|b| rotated_box(&b, axis, loc, angle)));
                mv.twist = Some(Twist {
                    axis,
                    loc,
                    angle,
                    step: JOINT_TWIST_SAFE_STEP_MM / r,
                });
            }
            // The final pose cannot be built: the reference discards the turn's
            // verdict (indeterminate) and sweeps the UNROTATED body — the same here.
            Err(_) => mv.taint = true,
        }
    }

    /// [`Self::uncarved_spec`] judged on its own (the reference the spring search's pair is
    /// tested against).
    #[cfg(test)]
    fn uncarved_departure(
        &self,
        backend: &mut impl GeometryBackend,
        moving: usize,
        other: usize,
        first: ([f64; 3], f64),
        candidate: &Candidate,
    ) -> Status {
        self.swept(
            backend,
            &self.uncarved_spec(moving, other, first, candidate),
        )
    }

    // After an unscrewed part turns the corner, judge against both full
    // bodies. The axial thread allowance ends at the bend.
    /// The second leg of `moving`'s L-shaped withdrawal (first leg `axis` × `length`)
    /// against `other`'s whole body, from the corner.
    fn uncarved_spec(
        &self,
        moving: usize,
        other: usize,
        (axis, length): ([f64; 3], f64),
        candidate: &Candidate,
    ) -> SweepSpec {
        SweepSpec {
            from: SweepFrom::corner(self.handles[moving], axis, length),
            mbox: self.sboxes[moving].map(|b| shifted_box(&b, axis, length)),
            axis: candidate.axis,
            travel: candidate.retraction,
            samples: sample_count(candidate.retraction),
            stat: self.handles[other],
            sbox: self.sboxes[other],
            excused: false,
            allowance: PRESS_FIT_ALLOWANCE,
        }
    }

    /// The sweeps of subassembly member `i` carried along `axis` by `travel` against `o`
    /// ([`SpringSearch::withdraw_groups`]): its whole body from the seat, then the near-seat
    /// sweep — a straight both-ways withdrawal's sweeps, with nothing exempt (no fastener
    /// joins the group to `o`).
    fn group_specs(&self, i: usize, o: usize, axis: [f64; 3], travel: f64) -> Vec<SweepSpec> {
        let spec = |travel, samples| SweepSpec {
            from: SweepFrom::Seat(self.handles[i]),
            mbox: self.sboxes[i],
            axis,
            travel,
            samples,
            stat: self.handles[o],
            sbox: self.sboxes[o],
            excused: self.coax.contains(i, o),
            allowance: PRESS_FIT_ALLOWANCE,
        };
        let (near, samples) = near_seat(travel);
        vec![spec(travel, sample_count(travel)), spec(near, samples)]
    }

    /// The worst verdict of `specs` judged in order ([`Self::swept`]), stopping at the
    /// first `Fail` (the worst cannot get worse).
    fn sweeps_until_fail(&self, backend: &mut impl GeometryBackend, specs: &[SweepSpec]) -> Status {
        let mut st = Status::Pass;
        for spec in specs {
            st = worst(st, self.swept(backend, spec));
            if st == Status::Fail {
                break;
            }
        }
        st
    }

    /// One `(m, o)` pair's verdict: `m`'s keyed turn against `o` (if keyed), then `m`'s
    /// straight withdrawal sweep against `o`, both box-gated.
    fn pair_pruned(
        &self,
        backend: &mut impl GeometryBackend,
        mv: &Mover,
        m: usize,
        k: usize,
        o: usize,
    ) -> Status {
        let PairSpecs { twist, sweeps } = self.pair_specs(mv, m, k, o);
        let mut status = Status::Pass;
        if let Some(t) = twist {
            status = t.status(backend);
            if status == Status::Fail {
                return Status::Fail;
            }
        }
        let t_pair = std::time::Instant::now();
        let st = self.sweeps_until_fail(backend, &sweeps);
        if t_pair.elapsed().as_secs_f64() > 1.0 {
            let vol = |x: &Option<BBox>| {
                x.map(|x| {
                    (0..3)
                        .map(|k| (x.max[k] - x.min[k]).max(0.0))
                        .product::<f64>()
                })
                .unwrap_or(f64::NAN)
            };
            let (_, sbox) = self.static_of(mv, m, (m, k), o);
            let Candidate {
                axis,
                retraction: r,
                ..
            } = self.cands[m][k];
            crate::ride_assembly::note(
                &format!(
                    "      pair #{m} vs #{o} ({st:?}, retraction {r:.1} mm along {:?}, box volumes {:.0} / {:.0} cm³)",
                    axis,
                    vol(&mv.bbox) / 1000.0,
                    vol(&sbox) / 1000.0
                ),
                t_pair,
            );
        }
        worst(status, st)
    }

    /// What [`Self::pair_pruned`] judges for `(m, o)` along candidate slot `k`: the keyed
    /// turn (when `m` turns into its seat), then the sweeps in its order — an L-shaped
    /// withdrawal's first leg and its near-seat sweep from the seat, then the second leg
    /// from the corner between both whole bodies ([`Self::corner_bodies`]: nothing exempt or
    /// excused any more); a straight one's sweep and, for a both-ways member, its near-seat
    /// sweep.
    fn pair_specs(&self, mv: &Mover, m: usize, k: usize, o: usize) -> PairSpecs {
        self.specs_along(mv, m, (m, k), o)
    }

    /// [`Self::pair_specs`] of `m` on the way `k` of `lead`: of its own, or, for a body that goes
    /// along ([`aboard`]), of its part's.
    fn specs_along(&self, mv: &Mover, m: usize, way: (usize, usize), o: usize) -> PairSpecs {
        if self.unjudged(m, o) {
            return PairSpecs {
                twist: None,
                sweeps: Vec::new(),
            };
        }
        let (stat, sbox) = self.static_of(mv, m, way, o);
        let (moving, mbox) = self.moving_of(mv, m, way, o);
        let twist = mv.twist.map(|twist| TwistSpec {
            body: self.handles[m],
            body_box: self.sboxes[m],
            stat,
            sbox,
            twist,
        });
        let Candidate {
            axis,
            retraction: r,
            pre,
        } = self.cands[way.0][way.1];
        let excused = self.coax.contains(m, o);
        let spec = |from, mbox, axis, travel, samples, excused| SweepSpec {
            from,
            mbox,
            axis,
            travel,
            samples,
            stat,
            sbox,
            excused,
            allowance: PRESS_FIT_ALLOWANCE,
        };
        let mut sweeps = Vec::with_capacity(4);
        sweeps.extend(self.tool_spec(m, o));
        if self.by_tool_alone(m) {
            return PairSpecs { twist, sweeps };
        }
        match pre {
            Some((a, l)) => {
                let (near, samples) = near_seat(l);
                sweeps.push(spec(
                    SweepFrom::Seat(moving),
                    mbox,
                    a,
                    l,
                    sample_count(l),
                    excused,
                ));
                sweeps.push(spec(
                    SweepFrom::Seat(moving),
                    mbox,
                    a,
                    near,
                    samples,
                    excused,
                ));
                let [(body, bbox), (whole, wbox)] = self.corner_bodies(mv, m, o);
                sweeps.push(SweepSpec {
                    from: SweepFrom::corner(body, a, l),
                    mbox: bbox.map(|b| shifted_box(&b, a, l)),
                    axis,
                    travel: r,
                    samples: sample_count(r),
                    stat: whole,
                    sbox: wbox,
                    excused: false,
                    allowance: PRESS_FIT_ALLOWANCE,
                });
            }
            None => {
                sweeps.push(spec(
                    SweepFrom::Seat(moving),
                    mbox,
                    axis,
                    r,
                    sample_count(r),
                    excused,
                ));
                if self.both_ways[way.0] {
                    let (near, samples) = near_seat(r);
                    sweeps.push(spec(
                        SweepFrom::Seat(moving),
                        mbox,
                        axis,
                        near,
                        samples,
                        excused,
                    ));
                }
            }
        }
        PairSpecs { twist, sweeps }
    }
}

impl LocatedGeom<'_> {
    /// [`sweep_pair`] of `spec`, memoized for the search's lifetime ([`SweepMemo`]). The
    /// same sweep comes back many times: every L-shaped candidate of a member that shares a
    /// first leg sweeps that leg again, and a member is judged again in every state it is
    /// tried in. A corner (the moving body carried along a first leg) is built only when the
    /// memo does not hold the sweep; one the backend cannot build leaves the sweep
    /// indeterminate. A sweep whose mesh half was planned already ([`PlanMemo`]) goes
    /// straight to its kernel half.
    fn swept(&self, backend: &mut impl GeometryBackend, spec: &SweepSpec) -> Status {
        let key = spec.key();
        if let Some(st) = self.sweeps.get(&key) {
            return st;
        }
        let st = match spec.from.build(backend) {
            Ok(h) => self.swept_at(backend, spec, &key, h),
            Err(()) => Status::Indeterminate,
        };
        self.sweeps.set(key, st);
        st
    }

    /// [`Self::swept`] with the moving body built (`moving`), not memoized here.
    fn swept_at(
        &self,
        backend: &mut impl GeometryBackend,
        spec: &SweepSpec,
        key: &SweepKey,
        moving: Handle,
    ) -> Status {
        match self.plans.get(key) {
            Some(plan) => settle(
                backend,
                plan,
                moving,
                spec.axis,
                spec.stat,
                spec.allowance,
                Some((spec.from, &self.resolves)),
            ),
            None => {
                // (Nothing of it where the moving body goes: clear.)
                let Some(stat) = self.piece_of(backend, spec).unwrap_or(Some(spec.stat)) else {
                    return Status::Pass;
                };
                sweep_pair_from(
                    backend,
                    moving,
                    (stat == spec.stat).then_some((spec.from, &self.resolves)),
                    spec.mbox.as_ref(),
                    spec.axis,
                    spec.travel,
                    spec.samples,
                    stat,
                    spec.sbox.as_ref(),
                    spec.excused,
                    spec.allowance,
                )
            }
        }
    }

    /// The part of `spec`'s static body that its moving one can meet at a sample, where the static
    /// one has no collision mesh ([`pieces`]). `None`: the whole of it is measured.
    fn piece_of(
        &self,
        backend: &mut impl GeometryBackend,
        spec: &SweepSpec,
    ) -> Option<Option<Handle>> {
        let (from, whole) = (spec.mbox?, spec.sbox?);
        let sound = spec.travel.is_finite() && spec.axis.iter().all(|x| x.is_finite());
        if !crate::collide::enabled() || !sound || backend.collision_mesh(spec.stat).is_some() {
            return None;
        }
        let window = sweep_window(&from, &whole, spec.axis, spec.travel, spec.samples)?;
        let at = |s| {
            let offset = sample_offset(spec.travel, spec.samples, s);
            shifted_box(&from, spec.axis, offset)
        };
        let ends = [at(window.start), at(window.end.saturating_sub(1))];
        let space = box_union(&ends, &[0, 1]);
        self.pieces.within(backend, spec.stat, &whole, &space)
    }

    /// The static body `m` meets as `o` along the `way` ([`Self::specs_along`]) and its box (a snap
    /// partner's carved static, a hole part with `m`'s thread zone cut for the way `m`
    /// leaves, an extra snap partner, else `o` itself) — the choice of [`Self::pair_pruned`]
    /// from the seat (the second leg of an L-shaped withdrawal: [`Self::corner_bodies`]).
    fn static_of(
        &self,
        mv: &Mover,
        m: usize,
        way: (usize, usize),
        o: usize,
    ) -> (Handle, Option<BBox>) {
        // (A snap is certified for the way its own part leaves.)
        let snapped = || self.extra[m].partner(o).filter(|_| way.0 == m);
        match mv.carved_partner {
            Some((p, c, b)) if p == o => (c, b),
            _ => self
                .threaded(o, m)
                .or_else(|| self.hole_cut(o, m, self.first_leg(way)))
                .or_else(snapped)
                .unwrap_or((self.handles[o], self.sboxes[o])),
        }
    }

    /// The body `m` moves as against `o` along the `way` and its box: its own (a
    /// hole part withdrawn from its seated screw carries its thread zone along — the screw
    /// moves the opposite way relative to it) — the same choice as [`Self::pair_pruned`].
    fn moving_of(
        &self,
        mv: &Mover,
        m: usize,
        way: (usize, usize),
        o: usize,
    ) -> (Handle, Option<BBox>) {
        self.threaded(m, o)
            .or_else(|| self.hole_cut(m, o, self.first_leg(way).map(|x| -x)))
            .unwrap_or((mv.moving, mv.bbox))
    }

    /// The bodies the SECOND leg of `m`'s L-shaped withdrawal is judged with against `o`
    /// (from the corner), each with its box: `m`'s own whole body in its pose (turned, for a
    /// keyed member) and `o`'s whole body — no exemption. Each exemption is certified for one
    /// straight motion only: a printed screw's thread zone for the screw turning along its
    /// thread axis (a member that leaves sideways with material still in the hole — a short
    /// fastener-exit first leg, [`fastener_exits`] — drags it through the hole's teeth), a
    /// snap's certified region for the pass along the joint's opening axis.
    fn corner_bodies(&self, mv: &Mover, m: usize, o: usize) -> [(Handle, Option<BBox>); 2] {
        let body = if mv.twist.is_some() {
            (mv.moving, mv.bbox)
        } else {
            (self.handles[m], self.sboxes[m])
        };
        [body, (self.handles[o], self.sboxes[o])]
    }

    /// The MESH half of [`Self::pair_pruned`] — PURE, so a member's pairs are judged in
    /// parallel: the same sweeps (`specs`, [`Self::pair_specs`]) on the bodies' meshes from
    /// `table`. A proven collision in any of them decides
    /// `Fail`; else the undecided samples are left for the kernel ([`resolve_pending`]),
    /// whose verdict — the worst of the sweeps — is the reference pair's.
    fn pair_mesh(
        &self,
        table: &std::collections::BTreeMap<usize, crate::collide::MeshInstance>,
        specs: &PairSpecs,
    ) -> PairEval {
        if specs.twist.is_some() {
            return PairEval::Exact;
        }
        let mut pending: Vec<PendingSweep> = Vec::new();
        for spec in &specs.sweeps {
            let (base, start) = match spec.from {
                SweepFrom::Seat(h) => (h, SweepStart::Seat(h)),
                SweepFrom::Corner(base, a, d) => {
                    let (axis, dist) = (a.map(f64::from_bits), f64::from_bits(d));
                    (base, SweepStart::Corner { base, axis, dist })
                }
            };
            let (Some(body), Some(stat)) = (table.get(&base.0), table.get(&spec.stat.0)) else {
                return PairEval::Exact;
            };
            let corner = match start {
                SweepStart::Seat(_) => None,
                SweepStart::Corner { axis, dist, .. } => {
                    let [x, y, z] = axis.map(|a| a * dist);
                    Some(body.moved(&crate::assembly::Transform::translation(x, y, z)))
                }
            };
            match mesh_sweep_plan(
                corner.as_ref().unwrap_or(body),
                stat,
                spec.mbox.as_ref(),
                spec.sbox.as_ref(),
                spec.axis,
                spec.travel,
                spec.samples,
                spec.excused,
                spec.allowance,
                1,
            ) {
                MeshSweep::Fail => return PairEval::Blocked(spec.key()),
                MeshSweep::Pending {
                    offsets,
                    indeterminate,
                } => {
                    if !offsets.is_empty() || indeterminate {
                        pending.push(PendingSweep {
                            start,
                            axis: spec.axis,
                            stat: spec.stat,
                            offsets,
                            indeterminate,
                        });
                    }
                }
            }
        }
        if pending.is_empty() {
            PairEval::Clear
        } else {
            PairEval::Pending(pending)
        }
    }

    /// Judge, IN PARALLEL on the meshes, every pair candidate slot `k` in `ks` of member `m`
    /// still needs against the `present` members (not memoized, not pending): a decided pair
    /// goes into its memo (a pair's verdict never depends on who else is present), an
    /// undecided one into `pending` for the kernel. Pairs the meshes cannot judge are left
    /// to the reference [`Self::pair_pruned`].
    #[allow(clippy::too_many_arguments)]
    fn prefill(
        &self,
        backend: &mut impl GeometryBackend,
        memos: &mut [PairMemo],
        pending: &mut PendingPairs,
        mv: &Mover,
        m: usize,
        ks: std::ops::Range<usize>,
        present: &[bool],
    ) {
        if !crate::collide::enabled()
            || mv.twist.is_some()
            || backend.collision_mesh(mv.moving).is_none()
        {
            return;
        }
        // Stage 1: each slot's likeliest blockers (the parts that blocked most often so far,
        // then the biggest) — one failing pair decides a slot. Stage 2: every other pair of
        // the slots stage 1 left undecided. A slot a memoized failing pair already decides
        // needs neither (the replay returns that `Fail` before reading any other pair).
        let open = |k: usize, o: usize, memos: &[PairMemo], pending: &PendingPairs| {
            o != m
                && present[o]
                && memos[k].get(m, o).is_none()
                && !pending.map.contains_key(&(k, m, o))
        };
        let decided = |k: usize, memos: &[PairMemo]| {
            (0..present.len())
                .any(|o| o != m && present[o] && memos[k].get(m, o) == Some(Status::Fail))
        };
        let vol = |b: &BBox| {
            (0..3)
                .map(|i| (b.max[i] - b.min[i]).max(0.0))
                .product::<f64>()
        };
        let mut likely: Vec<usize> = (0..present.len())
            .filter(|&o| o != m && present[o])
            .collect();
        likely.sort_by(|&x, &y| {
            pending
                .blocks
                .get(y)
                .cmp(&pending.blocks.get(x))
                .then(vol(&self.boxes[y]).total_cmp(&vol(&self.boxes[x])))
                .then(x.cmp(&y))
        });
        let ks: Vec<usize> = ks
            .filter(|&k| !decided(k, memos) && !self.on_its_thread(m, k, present))
            .collect();
        let first: Vec<(usize, usize)> = ks
            .iter()
            .flat_map(|&k| {
                likely
                    .iter()
                    .copied()
                    .filter(|&o| open(k, o, memos, pending))
                    .take(PREFILL_LIKELY)
                    .map(move |o| (k, o))
                    .collect::<Vec<_>>()
            })
            .collect();
        self.prefill_tasks(backend, memos, pending, mv, m, first.clone());
        // One bolt in the way decides a slot, and the others are often as many as the ways: ask
        // the kernel about the likeliest before all of them are meshed along each way.
        for (k, o) in first.into_iter().filter(|t| self.item(t.1).is_some()) {
            if decided(k, memos) || memos[k].get(m, o).is_some() {
                continue;
            }
            let st = self.pair_settled(backend, pending, mv, m, k, o);
            if let (Status::Fail, Some(b)) = (st, pending.blocks.get_mut(o)) {
                *b += 1;
            }
            memos[k].set(m, o, st);
        }
        let rest: Vec<(usize, usize)> = ks
            .iter()
            .copied()
            .filter(|&k| !decided(k, memos))
            .flat_map(|k| {
                (0..present.len())
                    .filter(|&o| open(k, o, memos, pending))
                    .map(move |o| (k, o))
                    .collect::<Vec<_>>()
            })
            .collect();
        self.prefill_tasks(backend, memos, pending, mv, m, rest);
    }

    /// The parallel mesh judgement of [`Self::prefill`]'s `tasks` (`(slot, other)` pairs).
    #[allow(clippy::too_many_arguments)]
    fn prefill_tasks(
        &self,
        backend: &mut impl GeometryBackend,
        memos: &mut [PairMemo],
        pending: &mut PendingPairs,
        mv: &Mover,
        m: usize,
        tasks: Vec<(usize, usize)>,
    ) {
        if tasks.is_empty() {
            return;
        }
        // The meshes (the backend, in a fixed order), then the pure part in parallel.
        let mut table: std::collections::BTreeMap<usize, crate::collide::MeshInstance> =
            Default::default();
        // Ways that share a first leg share its sweeps: one known to collide decides its pair,
        // and with it the slot.
        let mut blocked: BTreeSet<usize> = BTreeSet::new();
        let mut open: Vec<((usize, usize), PairSpecs)> = Vec::with_capacity(tasks.len());
        for (k, o) in tasks {
            let specs = self.pair_specs(mv, m, k, o);
            let collides = |s: &SweepSpec| self.sweeps.get(&s.key()) == Some(Status::Fail);
            if specs.sweeps.iter().any(collides) {
                memos[k].set(m, o, Status::Fail);
                blocked.insert(k);
            } else {
                open.push(((k, o), specs));
            }
        }
        open.retain(|((k, _), _)| !blocked.contains(k));
        let (tasks, specs): (Vec<_>, Vec<PairSpecs>) = open.into_iter().unzip();
        let mut want: Vec<Handle> = specs
            .iter()
            .flat_map(|p| &p.sweeps)
            .flat_map(|s| {
                let (SweepFrom::Seat(moving) | SweepFrom::Corner(moving, ..)) = s.from;
                [moving, s.stat]
            })
            .collect();
        want.sort_by_key(|h| h.0);
        want.dedup();
        for h in want {
            if let Some(inst) = backend.collision_mesh(h) {
                table.insert(h.0, inst);
            }
        }
        let evals: Vec<PairEval> = {
            use rayon::prelude::*;
            specs
                .par_iter()
                .map(|p| self.pair_mesh(&table, p))
                .collect()
        };
        for ((k, o), e) in tasks.into_iter().zip(evals) {
            match e {
                PairEval::Clear => memos[k].set(m, o, Status::Pass),
                PairEval::Blocked(sweep) => {
                    self.sweeps.set(sweep, Status::Fail);
                    if let Some(b) = pending.blocks.get_mut(o) {
                        *b += 1;
                    }
                    memos[k].set(m, o, Status::Fail);
                }
                PairEval::Pending(p) => {
                    pending.map.insert((k, m, o), p);
                }
                PairEval::Exact => {}
            }
        }
    }

    /// One pair's verdict for the replay: memoized by [`Self::prefill`] already, else its
    /// pending kernel samples, else the reference [`Self::pair_pruned`].
    fn pair_settled(
        &self,
        backend: &mut impl GeometryBackend,
        pending: &mut PendingPairs,
        mv: &Mover,
        m: usize,
        k: usize,
        o: usize,
    ) -> Status {
        match pending.map.remove(&(k, m, o)) {
            Some(p) => resolve_pending(backend, &p),
            None => self.pair_pruned(backend, mv, m, k, o),
        }
    }
}

/// The pairs [`LocatedGeom::prefill`] left to the kernel: `(candidate slot, moving, other)`
/// → its sweeps' undecided samples; and how often each member blocked a pair so far (the
/// order stage 1 tries blockers in — work order only, never a verdict).
struct PendingPairs {
    map: std::collections::BTreeMap<(usize, usize, usize), Vec<PendingSweep>>,
    blocks: Vec<u32>,
}

impl PendingPairs {
    fn new(n: usize) -> Self {
        PendingPairs {
            map: Default::default(),
            blocks: vec![0; n],
        }
    }
}

/// How many likely blockers per slot stage 1 of [`LocatedGeom::prefill`] judges.
const PREFILL_LIKELY: usize = 3;

/// The slot batches of [`LocatedGeom::status_pruned`]: the first certified clear candidate
/// decides, so a batch is only judged when the earlier ones failed — small first, growing.
fn prefill_batch(k: usize) -> Option<std::ops::Range<usize>> {
    const STARTS: [usize; 6] = [0, 2, 6, 14, 30, 62];
    let i = STARTS.iter().position(|&s| s == k)?;
    let end = STARTS.get(i + 1).copied().unwrap_or(usize::MAX);
    Some(k..end)
}

/// [`prefill_batch`] restarted at the diagonal tier (`tier`, the first diagonal slot): the
/// axis-aligned slots' batches stop at it, the diagonal slots grow their own batches from
/// it. Work order only — the replay decides in slot order either way.
fn tier_batch(k: usize, tier: usize) -> Option<std::ops::Range<usize>> {
    if k < tier {
        prefill_batch(k).map(|b| b.start..b.end.min(tier))
    } else {
        prefill_batch(k - tier).map(|b| b.start + tier..b.end.saturating_add(tier))
    }
}

/// A measured sweep distance above this (mm) certifies the samples within it clear
/// ([`sweep_pair`]).
pub(crate) const SWEEP_CLEAR_EPS: f64 = 1e-6;

/// How far (mm) the clipped static body of a sweep reaches beyond the moving body's swept
/// column ([`sweep_pair`]).
const SWEEP_CLIP_MARGIN_MM: f64 = 5.0;

/// ONE `(moving, static)` pair of [`sweep_overlap_status`] — the same sample grid, the
/// same per-sample decision — with bounding-box GATING: when both conservative boxes are
/// known, only the samples of the analytic [`sweep_window`] are visited, and of those
/// only the ones whose shifted moving box is not provably apart from `sbox`
/// ([`box_separation`]) reach the kernel. A skipped sample is a proven clear one (its
/// common volume is provably `0`). Without both boxes every sample is measured, exactly
/// as the reference does.
#[allow(clippy::too_many_arguments)]
pub(crate) fn sweep_pair(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    mbox: Option<&BBox>,
    axis: [f64; 3],
    retraction: f64,
    samples: usize,
    stat: Handle,
    sbox: Option<&BBox>,
    excused: bool,
    allowance: f64,
) -> Status {
    sweep_pair_from(
        backend, moving, None, mbox, axis, retraction, samples, stat, sbox, excused, allowance,
    )
}

impl LocatedGeom<'_> {
    /// The pair `(m, o)` of the spring search along candidate slot `k`: [`Self::pair_specs`],
    /// then — for an L-shaped withdrawal of a part engaged in a printed screw — the second
    /// leg against its screw mate's whole body ([`Self::uncarved_spec`]). `o` is that
    /// mate exactly when the search's screw check names it: a pair is judged only while both
    /// members are present, and then the member's one engaged screw is its screw with `o`
    /// (with two engaged ones the member is not tried), so the pair's verdict is the same in
    /// every state that judges it.
    fn mover_specs(
        &self,
        mv: &Mover,
        m: usize,
        k: usize,
        o: usize,
        screws: &[SpringScrew],
    ) -> PairSpecs {
        let mut specs = self.pair_specs(mv, m, k, o);
        let candidate = &self.cands[m][k];
        if let Some(first) = candidate.pre {
            let mate = |s: &SpringScrew| if m == s.thread { s.hole } else { s.thread };
            if screws.iter().any(|s| mate(s) == o) {
                specs
                    .sweeps
                    .push(self.uncarved_spec(m, o, first, candidate));
            }
        }
        specs
    }

    /// [`member_from_pairs`] of row `row` against the `present` members, without its scan:
    /// the same verdict — `Fail` when some present pair fails, else the worst of `seed` and
    /// every present pair — with each pair's verdict (`specs`, a pure function of the pair)
    /// kept in `truth`. A pair verdict is the worst of its sweeps, so one sweep proven to
    /// collide on the meshes decides it: the unjudged pairs are planned on the meshes first
    /// ([`Self::plan_pairs`]), in growing batches in member order, and the kernel measures
    /// their undecided samples only when no planned sweep collides — then pair by pair in
    /// member order up to the first `Fail`, as the scan would.
    fn row_verdict(
        &self,
        backend: &mut impl GeometryBackend,
        truth: &mut PairMemo,
        row: usize,
        present: &[bool],
        seed: Status,
        specs: &dyn Fn(usize) -> PairSpecs,
    ) -> Status {
        let others = |o: &usize| *o != row && present[*o];
        if (0..present.len())
            .filter(others)
            .any(|o| truth.get(row, o) == Some(Status::Fail))
        {
            return Status::Fail;
        }
        let unknown: Vec<usize> = (0..present.len())
            .filter(others)
            .filter(|&o| truth.get(row, o).is_none())
            .collect();
        let mut corners = Corners::new();
        let mut deferred = Vec::new();
        let mut start = 0;
        let mut size = ROW_BATCH;
        while start < unknown.len() {
            let end = unknown.len().min(start.saturating_add(size));
            let batch: Vec<(usize, PairSpecs)> =
                unknown[start..end].iter().map(|&o| (o, specs(o))).collect();
            self.plan_pairs(backend, &batch, &mut corners);
            let mut failed = false;
            for (o, p) in batch {
                match self.pair_known(&p) {
                    Some(st) => {
                        truth.set(row, o, st);
                        failed |= st == Status::Fail;
                    }
                    None => deferred.push((o, p)),
                }
            }
            if failed {
                return Status::Fail;
            }
            start = end;
            size = size.saturating_mul(2);
        }
        for ((o, _), st) in deferred
            .iter()
            .zip(self.pair_values(backend, &deferred, &mut corners))
        {
            truth.set(row, *o, st);
            if st == Status::Fail {
                return Status::Fail;
            }
        }
        (0..present.len()).filter(others).fold(seed, |acc, o| {
            worst(acc, truth.get(row, o).unwrap_or(Status::Indeterminate))
        })
    }

    /// The first `present` member whose pair with `row` the scan of [`member_from_pairs`]
    /// holds at `Fail` after the failing judgements `history` records: each judgement that
    /// met none held already added its first failing present member. The judgements not
    /// replayed yet are replayed now, judging their pairs as [`Self::first_fail`] does.
    fn replayed_obstacle(
        &self,
        backend: &mut impl GeometryBackend,
        truth: &mut PairMemo,
        history: &mut RowHistory,
        row: usize,
        present: &[bool],
        specs: &dyn Fn(usize) -> PairSpecs,
    ) -> Option<usize> {
        while let Some(call) = history.calls.get(history.replayed) {
            if !history.fails.iter().any(|&o| has_bit(call, o)) {
                let members: Vec<usize> = (0..present.len())
                    .filter(|&o| o != row && has_bit(call, o))
                    .collect();
                if let Some(o) = self.first_fail(backend, truth, row, &members, specs) {
                    history.fails.push(o);
                }
            }
            history.replayed += 1;
        }
        (0..present.len())
            .filter(|&o| o != row && present[o])
            .find(|o| history.fails.contains(o))
    }

    /// The first of `members` (in their order) whose pair with `row` fails — the pair the
    /// scan of [`member_from_pairs`] over them stops at — each pair judged as
    /// [`Self::row_verdict`] judges it and kept in `truth`: planned on the meshes in growing
    /// batches, the kernel measuring them in order up to the first `Fail`.
    fn first_fail(
        &self,
        backend: &mut impl GeometryBackend,
        truth: &mut PairMemo,
        row: usize,
        members: &[usize],
        specs: &dyn Fn(usize) -> PairSpecs,
    ) -> Option<usize> {
        let mut corners = Corners::new();
        let mut start = 0;
        let mut size = ROW_BATCH;
        while start < members.len() {
            let end = members.len().min(start.saturating_add(size));
            let mut batch: Vec<(usize, PairSpecs)> = members[start..end]
                .iter()
                .filter(|&&o| truth.get(row, o).is_none())
                .map(|&o| (o, specs(o)))
                .collect();
            self.plan_pairs(backend, &batch, &mut corners);
            batch.reverse();
            for &o in &members[start..end] {
                let st = match truth.get(row, o) {
                    Some(st) => st,
                    None => {
                        let Some((_, p)) = batch.pop() else {
                            continue;
                        };
                        let st = self.pair_value(backend, &p, &mut corners);
                        truth.set(row, o, st);
                        st
                    }
                };
                if st == Status::Fail {
                    return Some(o);
                }
            }
            start = end;
            size = size.saturating_mul(2);
        }
        None
    }

    /// A pair's verdict from the judged sweeps alone: `Fail` when one of its sweeps failed,
    /// the worst of them when every one is judged and there is no keyed turn, else `None`
    /// (the kernel must finish it).
    fn pair_known(&self, p: &PairSpecs) -> Option<Status> {
        let mut acc = Status::Pass;
        let mut open = p.twist.is_some();
        for spec in &p.sweeps {
            match self.sweeps.get(&spec.key()) {
                Some(Status::Fail) => return Some(Status::Fail),
                Some(st) => acc = worst(acc, st),
                None => open = true,
            }
        }
        (!open).then_some(acc)
    }

    /// A pair's verdict judged in full — the verdict of [`Self::pair_pruned`] (and its
    /// screw-mate departure): the judged sweeps' when they decide it ([`Self::pair_known`]),
    /// else the keyed turn, then the sweeps in order up to the first `Fail` ([`Self::swept`],
    /// the corners shared through `corners`).
    fn pair_value(
        &self,
        backend: &mut impl GeometryBackend,
        p: &PairSpecs,
        corners: &mut Corners,
    ) -> Status {
        if let Some(st) = self.pair_known(p) {
            return st;
        }
        let mut status = Status::Pass;
        if let Some(t) = p.twist {
            status = t.status(backend);
            if status == Status::Fail {
                return Status::Fail;
            }
        }
        for spec in &p.sweeps {
            let key = spec.key();
            let sweep = match self.sweeps.get(&key) {
                Some(s) => s,
                None => {
                    let s = match corner_of(backend, corners, spec.from) {
                        Ok(h) => self.swept_at(backend, spec, &key, h),
                        Err(()) => Status::Indeterminate,
                    };
                    self.sweeps.set(key, s);
                    s
                }
            };
            status = worst(status, sweep);
            if status == Status::Fail {
                break;
            }
        }
        status
    }

    /// [`Self::pair_value`] of each of `pairs` IN ORDER up to the first `Fail`: the verdicts
    /// of the pairs before it and that `Fail` (none after it) — the deferred pairs of a row,
    /// which the scan judges one by one up to its first failing pair.
    ///
    /// Their kernel halves are measured TOGETHER: every unjudged sweep's planned undecided
    /// samples ([`PlanMemo`]), its bodies clipped as [`resolve_offsets`] clips them, go into
    /// ONE [`GeometryBackend::pair_queries_until`] batch in the scan's order (pair by pair,
    /// sweep by sweep, sample by sample; a kernel half judged before or met earlier in the
    /// batch is not measured again), stopping at the first failing sample — the first one
    /// the scan meets, since a failing sample fails its sweep, its pair and the row. The
    /// verdicts are then read in that order exactly as [`Self::pair_value`] reads them,
    /// filling the memos alike, so they are its verdicts bit for bit: each answer is the
    /// serial call's ([`offset_queries`]), and no answer after the first failing sample is
    /// read. Pairs the batch does not take (a keyed turn, a sweep without a planned mesh
    /// half, sweeps of different allowances) are judged by [`Self::pair_value`], in order.
    fn pair_values(
        &self,
        backend: &mut impl GeometryBackend,
        pairs: &[(usize, PairSpecs)],
        corners: &mut Corners,
    ) -> Vec<Status> {
        // The unjudged sweeps, in the scan's order, each with its planned kernel half.
        let mut open: Vec<(&SweepSpec, Vec<f64>)> = Vec::new();
        let mut allowance = None;
        let mut batched = true;
        'pairs: for (_, p) in pairs {
            if p.twist.is_some() {
                batched = false;
                break;
            }
            for spec in &p.sweeps {
                let key = spec.key();
                if self.sweeps.get(&key).is_some() {
                    continue;
                }
                match self.plans.get(&key) {
                    Some(MeshSweep::Pending { offsets, .. })
                        if !offsets.is_empty()
                            && *allowance.get_or_insert(spec.allowance.to_bits())
                                == spec.allowance.to_bits() =>
                    {
                        open.push((spec, offsets));
                    }
                    _ => {
                        batched = false;
                        break 'pairs;
                    }
                }
            }
        }
        let (true, Some(allowance)) = (batched, allowance.map(f64::from_bits)) else {
            let mut out = Vec::with_capacity(pairs.len());
            for (_, p) in pairs {
                let st = self.pair_value(backend, p, corners);
                out.push(st);
                if st == Status::Fail {
                    break;
                }
            }
            return out;
        };
        // The moving bodies first (the corners outlive the batch, as [`Self::pair_value`]'s
        // do), then each kernel half not judged yet: its clipped bodies and its samples.
        for (spec, _) in &open {
            let _ = corner_of(backend, corners, spec.from);
        }
        let mark = backend.arena_mark();
        // Each half not judged yet, once, with the clips of its bodies — all the halves'
        // clips built together ([`clip_bodies`]), then their samples: its key, spec,
        // offsets and moving body, and where its static and moving bodies' clips are in
        // `clips` (`None`: measured whole).
        type Half<'a> = (
            ResolveKey,
            &'a SweepSpec,
            &'a [f64],
            Handle,
            [Option<usize>; 2],
        );
        let mut todo: Vec<Half> = Vec::new();
        let mut clips: Vec<(Handle, BBox)> = Vec::new();
        for (spec, offsets) in &open {
            let Some(Ok(moving)) = corners.get(&spec.from).copied().or(match spec.from {
                SweepFrom::Seat(h) => Some(Ok(h)),
                SweepFrom::Corner(..) => None,
            }) else {
                continue;
            };
            let key = resolve_key(spec, offsets);
            if self.resolves.get(&key).is_some() || todo.iter().any(|t| t.0 == key) {
                continue;
            }
            crate::collide::stats::bump(&crate::collide::stats::KERNEL);
            let boxes = clip_boxes(backend, moving, spec.axis, offsets, spec.stat);
            let mut at = [None; 2];
            for (slot, (body, b)) in at
                .iter_mut()
                .zip([(spec.stat, boxes[0]), (moving, boxes[1])])
            {
                if let Some(b) = b {
                    *slot = Some(clips.len());
                    clips.push((body, b));
                }
            }
            todo.push((key, spec, offsets.as_slice(), moving, at));
        }
        let clipped = clip_bodies(backend, &clips);
        let mut halves: BTreeMap<ResolveKey, std::ops::Range<usize>> = BTreeMap::new();
        let mut queries = Vec::new();
        for (key, spec, offsets, moving, [stat_at, moving_at]) in todo {
            let body = |at: Option<usize>, whole: Handle| at.map_or(whole, |i| clipped[i]);
            let (moving, stat) = (body(moving_at, moving), body(stat_at, spec.stat));
            let start = queries.len();
            queries.extend(offset_queries(moving, spec.axis, offsets, stat));
            halves.insert(key, start..queries.len());
        }
        let answers = backend.pair_queries_until(&queries, &|a| sample_fails(a, allowance));
        // The scan's reading: [`Self::pair_value`] with each kernel half read off the batch.
        let mut out = Vec::with_capacity(pairs.len());
        for (_, p) in pairs {
            let st = match self.pair_known(p) {
                Some(st) => st,
                None => {
                    let mut status = Status::Pass;
                    for spec in &p.sweeps {
                        let key = spec.key();
                        let sweep = match self.sweeps.get(&key) {
                            Some(s) => s,
                            None => {
                                let s = match corner_of(backend, corners, spec.from) {
                                    Ok(h) => self.batched_sweep(
                                        backend,
                                        spec,
                                        &key,
                                        h,
                                        (&halves, &answers),
                                    ),
                                    Err(()) => Status::Indeterminate,
                                };
                                self.sweeps.set(key, s);
                                s
                            }
                        };
                        status = worst(status, sweep);
                        if status == Status::Fail {
                            break;
                        }
                    }
                    status
                }
            };
            out.push(st);
            if st == Status::Fail {
                break;
            }
        }
        let _ = backend.arena_truncate(mark);
        out
    }

    /// [`Self::swept_at`] of `spec` (its moving body `moving`) with its kernel half read off
    /// a [`Self::pair_values`] batch (`halves`: each measured half's answers): the planned
    /// half settled as [`settle`] settles it, the half memoized ([`ResolveMemo`]) as there.
    /// A half the batch did not answer in full is measured here ([`resolve_offsets`]); a
    /// sweep without a planned half is [`Self::swept_at`]'s.
    fn batched_sweep(
        &self,
        backend: &mut impl GeometryBackend,
        spec: &SweepSpec,
        key: &SweepKey,
        moving: Handle,
        (halves, answers): (
            &BTreeMap<ResolveKey, std::ops::Range<usize>>,
            &[Option<crate::geom::PairAnswer>],
        ),
    ) -> Status {
        let Some(MeshSweep::Pending {
            offsets,
            indeterminate,
        }) = self.plans.get(key)
        else {
            return self.swept_at(backend, spec, key, moving);
        };
        let half = if offsets.is_empty() {
            Status::Pass
        } else {
            let rkey = resolve_key(spec, &offsets);
            match self.resolves.get(&rkey) {
                Some(st) => st,
                None => {
                    let st = halves
                        .get(&rkey)
                        .and_then(|r| answers.get(r.clone()))
                        .and_then(|a| offsets_verdict(a, spec.allowance))
                        .unwrap_or_else(|| {
                            resolve_offsets(
                                backend,
                                moving,
                                spec.axis,
                                &offsets,
                                spec.stat,
                                spec.allowance,
                            )
                        });
                    self.resolves.set(rkey, st);
                    st
                }
            }
        };
        worst(
            half,
            if indeterminate {
                Status::Indeterminate
            } else {
                Status::Pass
            },
        )
    }

    /// [`Self::plan_sweeps`] of the pairs `pairs`, a pair's sweeps in its order: each
    /// round plans the next sweep of every pair not failed yet.
    fn plan_pairs(
        &self,
        backend: &mut impl GeometryBackend,
        pairs: &[(usize, PairSpecs)],
        corners: &mut Corners,
    ) {
        let rounds = pairs.iter().map(|(_, p)| p.sweeps.len()).max().unwrap_or(0);
        for round in 0..rounds {
            self.plan_sweeps(
                backend,
                pairs
                    .iter()
                    .filter(|(_, p)| self.pair_known(p) != Some(Status::Fail))
                    .filter_map(|(_, p)| p.sweeps.get(round)),
                corners,
            );
        }
    }

    /// Plan `specs` on the meshes ahead of their kernel halves ([`mesh_sweep_plan`], in
    /// parallel), each not yet judged or planned prepared as [`Self::swept`] and
    /// [`sweep_pair`] prepare it: its moving body built (one the backend cannot build makes
    /// the sweep indeterminate), its box gate (provably apart at every sample: clear), both
    /// bodies' meshes (a body without one leaves the sweep to the kernel). A plan that fails
    /// or leaves the kernel nothing decides the sweep ([`settle`]); any other is kept
    /// ([`PlanMemo`]) for its kernel half.
    ///
    /// The meshes are those of [`GeometryBackend::collision_mesh`], made for the same bodies:
    /// the moving body's of each sweep, then the static body's of each whose moving body has
    /// one. A corner is a moved shape, which borrows its source's mesh when that source is
    /// meshed by the time the corner is built — so while a corner is still to be built
    /// here, the sweeps are prepared one by one in order, each meshing its bodies before the
    /// next one builds; with none to build, the order of the meshing can change no mesh, and
    /// all of them are made at once ([`GeometryBackend::collision_meshes`], in parallel).
    fn plan_sweeps<'s>(
        &self,
        backend: &mut impl GeometryBackend,
        specs: impl Iterator<Item = &'s SweepSpec>,
        corners: &mut Corners,
    ) {
        let specs: Vec<&SweepSpec> = specs.collect();
        let builds = specs.iter().any(|s| {
            matches!(s.from, SweepFrom::Corner(..))
                && !corners.contains_key(&s.from)
                && self.corner_meshes.get(&s.from).is_none()
        });
        let mut seen = std::collections::BTreeSet::new();
        let mut tasks = Vec::new();
        // With nothing to build: each sweep to mesh, its moving body's mesh or that body.
        type Ready = (
            SweepSpec,
            SweepKey,
            Result<Option<crate::collide::MeshInstance>, Handle>,
        );
        let mut ready: Vec<Ready> = Vec::new();
        for spec in specs {
            let key = spec.key();
            if self.sweeps.get(&key).is_some() || self.plans.has(&key) || !seen.insert(key) {
                continue;
            }
            // A corner meshed before was built: it is not built again for its mesh.
            let meshed = match spec.from {
                SweepFrom::Corner(..) => self.corner_meshes.get(&spec.from),
                SweepFrom::Seat(_) => None,
            };
            let moving = match meshed {
                Some(_) => None,
                None => match corner_of(backend, corners, spec.from) {
                    Ok(h) => Some(h),
                    Err(()) => {
                        self.sweeps.set(key, Status::Indeterminate);
                        continue;
                    }
                },
            };
            let open = gate_window(
                spec.mbox.as_ref(),
                spec.sbox.as_ref(),
                spec.axis,
                spec.travel,
                spec.samples,
            );
            if open.is_none() {
                self.sweeps.set(key, Status::Pass);
                continue;
            }
            if !crate::collide::enabled() {
                continue;
            }
            let moving = match (meshed, moving) {
                (Some(mesh), _) => Ok(mesh),
                (None, Some(h)) => Err(h),
                (None, None) => Ok(None),
            };
            if !builds {
                ready.push((*spec, key, moving));
                continue;
            }
            let mi = match moving {
                Ok(mesh) => mesh,
                Err(h) => {
                    let mesh = backend.collision_mesh(h);
                    if let SweepFrom::Corner(..) = spec.from {
                        self.corner_meshes.set(spec.from, mesh.clone());
                    }
                    mesh
                }
            };
            let Some(mi) = mi else {
                continue;
            };
            let Some(si) = backend.collision_mesh(spec.stat) else {
                continue;
            };
            tasks.push((*spec, key, mi, si));
        }
        if !ready.is_empty() {
            let bodies: Vec<Handle> = ready
                .iter()
                .filter_map(|r| r.2.as_ref().err().copied())
                .collect();
            let mut made = backend.collision_meshes(&bodies).into_iter();
            let mut moved = Vec::new();
            for (spec, key, moving) in ready {
                let mi = match moving {
                    Ok(mesh) => mesh,
                    Err(_) => {
                        let mesh = made.next().flatten();
                        if let SweepFrom::Corner(..) = spec.from {
                            self.corner_meshes.set(spec.from, mesh.clone());
                        }
                        mesh
                    }
                };
                if let Some(mi) = mi {
                    moved.push((spec, key, mi));
                }
            }
            let stats: Vec<Handle> = moved.iter().map(|(spec, _, _)| spec.stat).collect();
            for ((spec, key, mi), si) in moved.into_iter().zip(backend.collision_meshes(&stats)) {
                if let Some(si) = si {
                    tasks.push((spec, key, mi, si));
                }
            }
        }
        self.plan_tasks(tasks);
    }

    /// The mesh halves of `tasks` (each a sweep with its two meshes, not judged or planned
    /// yet), in parallel ([`mesh_sweep_plan`]): a plan that fails or leaves the kernel
    /// nothing decides its sweep ([`settle`]); any other is kept ([`PlanMemo`]).
    fn plan_tasks(&self, tasks: Vec<PlanTask>) {
        use rayon::prelude::*;
        // Few plans leave threads idle: each then judges its samples ahead on them.
        let ahead = (rayon::current_num_threads() / tasks.len().max(1)).clamp(1, MESH_AHEAD_MAX);
        let plans: Vec<MeshSweep> = tasks
            .par_iter()
            .map(|(s, _, mi, si)| {
                mesh_sweep_plan(
                    mi,
                    si,
                    s.mbox.as_ref(),
                    s.sbox.as_ref(),
                    s.axis,
                    s.travel,
                    s.samples,
                    s.excused,
                    s.allowance,
                    ahead,
                )
            })
            .collect();
        for ((_, key, _, _), plan) in tasks.into_iter().zip(plans) {
            match plan {
                MeshSweep::Fail => self.sweeps.set(key, Status::Fail),
                MeshSweep::Pending {
                    offsets,
                    indeterminate,
                } if offsets.is_empty() => self.sweeps.set(
                    key,
                    if indeterminate {
                        Status::Indeterminate
                    } else {
                        Status::Pass
                    },
                ),
                plan => self.plans.set(key, plan),
            }
        }
    }
}

/// One sweep [`LocatedGeom::plan_tasks`] plans: its spec and key, its moving body's mesh and
/// its static body's.
type PlanTask = (
    SweepSpec,
    SweepKey,
    crate::collide::MeshInstance,
    crate::collide::MeshInstance,
);

/// How many unjudged pairs [`LocatedGeom::row_verdict`] plans first; each later batch is
/// twice the last. A blocked member's first collision usually comes early, so a failing
/// row plans few pairs beyond the ones the member scan would judge, while a passing row —
/// whose pairs are all judged anyway — soon plans many at once (in parallel).
const ROW_BATCH: usize = 1;

/// The corners of one row judgement by their description: each built once and shared by
/// every sweep that starts there (they live until the caller truncates its arena mark).
type Corners = BTreeMap<SweepFrom, Result<Handle, ()>>;

/// The moving body `from` describes ([`SweepFrom::build`]), a corner through `corners`.
fn corner_of(
    backend: &mut impl GeometryBackend,
    corners: &mut Corners,
    from: SweepFrom,
) -> Result<Handle, ()> {
    match from {
        SweepFrom::Seat(h) => Ok(h),
        SweepFrom::Corner(..) => *corners.entry(from).or_insert_with(|| from.build(backend)),
    }
}

/// `present` as a bit set: member `o` is bit `o % 64` of word `o / 64`.
fn bits_of(present: &[bool]) -> Vec<u64> {
    let mut bits = vec![0u64; present.len().div_ceil(64)];
    for (o, _) in present.iter().enumerate().filter(|(_, p)| **p) {
        bits[o / 64] |= 1 << (o % 64);
    }
    bits
}

/// Whether member `o` is in the bit set `bits` ([`bits_of`]).
fn has_bit(bits: &[u64], o: usize) -> bool {
    bits.get(o / 64).is_some_and(|w| (w >> (o % 64)) & 1 == 1)
}

/// The failing judgements of one member row of the spring search ([`SpringSearch::obstacle`]).
#[derive(Default)]
struct RowHistory {
    /// The present members of each judgement whose verdict was `Fail` ([`bits_of`]), in
    /// judgement order.
    calls: Vec<Vec<u64>>,
    /// How many of them are replayed into `fails`.
    replayed: usize,
    /// The members whose pair the reference scan ([`member_from_pairs`]) would hold at
    /// `Fail` after those judgements: per judgement that met none of them present, its first
    /// failing present member.
    fails: Vec<usize>,
}

/// [`sweep_pair`]; with `resolves`, the kernel half of its mesh path (the samples the meshes
/// left undecided) is memoized under `from`, the description `moving` was built from
/// ([`ResolveMemo`]): two sweeps of one pair along one axis often leave the kernel the
/// same samples (the seat, which every sweep of the pair ends at).
#[allow(clippy::too_many_arguments)]
fn sweep_pair_from(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    resolves: Option<(SweepFrom, &ResolveMemo)>,
    mbox: Option<&BBox>,
    axis: [f64; 3],
    retraction: f64,
    samples: usize,
    stat: Handle,
    sbox: Option<&BBox>,
    excused: bool,
    allowance: f64,
) -> Status {
    let gate = match (mbox, sbox) {
        (Some(a), Some(b)) if retraction.is_finite() && axis.iter().all(|x| x.is_finite()) => {
            Some((a, b))
        }
        _ => None,
    };
    let window = match gate {
        None => 0..samples,
        Some((a, b)) => match sweep_window(a, b, axis, retraction, samples) {
            // Provably apart at every sample: no boolean can measure an overlap.
            None => return Status::Pass,
            Some(w) => w,
        },
    };
    // MESH path ([`crate::collide`]): both bodies meshed, each sample judged on the meshes
    // (the same grid, the same gates); only an undecided sample goes to the kernel.
    if crate::collide::enabled() {
        if let Some(mi) = backend.collision_mesh(moving) {
            if let Some(si) = backend.collision_mesh(stat) {
                let plan = mesh_sweep_plan(
                    &mi, &si, mbox, sbox, axis, retraction, samples, excused, allowance, 1,
                );
                return settle(backend, plan, moving, axis, stat, allowance, resolves);
            }
        }
    }
    let mut saw_indeterminate = false;
    // The STATIC body CLIPPED to the moving body's swept column (its boxes over the window,
    // + `SWEEP_CLIP_MARGIN_MM`): every sampled pose lies inside the column, so its common
    // volume with the clipped body is exactly its common volume with the whole one, and its
    // distance to the whole one is at least min(distance to the clipped one, the margin) —
    // the kernel then works on the part of a big body (a track segment, a frame) that can
    // matter, not on all of it. A clip the kernel cannot build keeps the whole body.
    let whole = [moving, stat];
    let (mut stat, mut moving) = (stat, moving);
    let mut clip_margin = f64::INFINITY;
    let mut mark = None;
    if let (Some((a, b)), Some(first)) = (gate, window.clone().next()) {
        let last = window.end.saturating_sub(1).max(first);
        let (t0, t1) = (
            sample_offset(retraction, samples, first),
            sample_offset(retraction, samples, last),
        );
        let (s0, s1) = (shifted_box(a, axis, t0), shifted_box(a, axis, t1));
        let m = SWEEP_CLIP_MARGIN_MM;
        let col = BBox {
            min: std::array::from_fn(|k| s0.min[k].min(s1.min[k]) - m),
            max: std::array::from_fn(|k| s0.max[k].max(s1.max[k]) + m),
        };
        let vol = |x: &BBox| {
            (0..3)
                .map(|k| (x.max[k] - x.min[k]).max(0.0))
                .product::<f64>()
        };
        // Worth it only when the static body reaches well beyond the column.
        if vol(b) > 4.0 * vol(&col) {
            mark.get_or_insert_with(|| backend.arena_mark());
            let clipped = backend
                .box3(
                    col.max[0] - col.min[0],
                    col.max[1] - col.min[1],
                    col.max[2] - col.min[2],
                )
                .and_then(|bx| backend.translate(bx, col.min[0], col.min[1], col.min[2]))
                .and_then(|bx| backend.intersect(stat, bx));
            if let Ok(c) = clipped {
                match backend.measure_bbox(c) {
                    Ok(cb) if (0..3).all(|k| cb.min[k].is_finite() && cb.max[k] >= cb.min[k]) => {
                        stat = c;
                        clip_margin = m;
                    }
                    // Nothing of the static body in the column: every pose is clear (an EMPTY common: no box, no volume).
                    _ if backend.volume(c).is_ok_and(|v| v == 0.0) => {
                        if let Some(mk) = mark {
                            let _ = backend.arena_truncate(mk);
                        }
                        return Status::Pass;
                    }
                    // Unmeasurable: the whole body.
                    _ => {}
                }
            }
        }
        // The MOVING body clipped likewise, to the part of it that can come near the static
        // one at some sampled offset (the static box + the margin, swept back over the
        // window's offsets): a moving point outside it lies more than the margin from the
        // static box at every sample, so the common volume is exactly the clipped one's and
        // the distance at least min(the clipped one's, the margin) — two big neighbours
        // (track segments glued end to end) are then measured at their joint only.
        let span = |k: usize| {
            let (u, v) = (-t0 * axis[k], -t1 * axis[k]);
            (u.min(v), u.max(v))
        };
        let near = BBox {
            min: std::array::from_fn(|k| (b.min[k] - m + span(k).0).max(a.min[k])),
            max: std::array::from_fn(|k| (b.max[k] + m + span(k).1).min(a.max[k])),
        };
        if (0..3).all(|k| near.max[k] > near.min[k]) && vol(a) > 4.0 * vol(&near) {
            mark.get_or_insert_with(|| backend.arena_mark());
            let clipped = backend
                .box3(
                    near.max[0] - near.min[0],
                    near.max[1] - near.min[1],
                    near.max[2] - near.min[2],
                )
                .and_then(|bx| backend.translate(bx, near.min[0], near.min[1], near.min[2]))
                .and_then(|bx| backend.intersect(moving, bx));
            if let Ok(c) = clipped {
                match backend.measure_bbox(c) {
                    Ok(cb) if (0..3).all(|k| cb.min[k].is_finite() && cb.max[k] >= cb.min[k]) => {
                        moving = c;
                        clip_margin = m;
                    }
                    // Nothing of the moving body comes near: every pose is clear (an EMPTY common: no box, no volume).
                    _ if backend.volume(c).is_ok_and(|v| v == 0.0) => {
                        if let Some(mk) = mark {
                            let _ = backend.arena_truncate(mk);
                        }
                        return Status::Pass;
                    }
                    // Unmeasurable: the whole body.
                    _ => {}
                }
            }
        }
    }
    // What is left of a body without a collision mesh (a bought plate with one face the mesher cannot
    // follow) mostly has one, and its common volumes are the whole body's. (Not beside a loose sheet:
    // [`pieces`].)
    if clip_margin.is_finite()
        && crate::collide::enabled()
        && whole.iter().all(|&h| backend.all_solid(h))
    {
        let meshes = (backend.collision_mesh(moving), backend.collision_mesh(stat));
        if let (Some(mi), Some(si)) = meshes {
            let plan = mesh_sweep_plan(
                &mi, &si, mbox, sbox, axis, retraction, samples, excused, allowance, 1,
            );
            let st = settle(backend, plan, moving, axis, stat, allowance, None);
            if let Some(mk) = mark {
                let _ = backend.arena_truncate(mk);
            }
            return st;
        }
    }
    // Offsets certified clear by a measured DISTANCE: a translation by Δ along the unit axis
    // moves every point by exactly |Δ|, so a sample `d` apart from the other body proves every
    // offset within `d` of it disjoint (no common volume at all) — those samples need no
    // boolean. (The kernel's SEPARATION is 0 for touching, overlapping or nested solids —
    // not its boundary distance, which reads a body wholly inside a compound as apart.)
    let mut clear: Option<(f64, f64)> = None;
    let st = (|| {
        for s in window {
            let offset = sample_offset(retraction, samples, s);
            if !offset.is_finite() {
                saw_indeterminate = true;
                continue;
            }
            if offset == 0.0 && excused {
                // The intended coaxial shaft-in-bore overlap at the seat: not a collision.
                continue;
            }
            if let Some((a, b)) = gate {
                if box_separation(&shifted_box(a, axis, offset), b).is_some() {
                    continue;
                }
            }
            if clear.is_some_and(|(lo, hi)| offset > lo && offset < hi) {
                continue;
            }
            let moved = match translate_sample(backend, moving, axis, offset) {
                Ok(h) => h,
                Err(()) => {
                    saw_indeterminate = true;
                    continue;
                }
            };
            if let Ok(d) = backend.separation(moved, stat) {
                let d = d.min(clip_margin);
                if d.is_finite() && d > SWEEP_CLEAR_EPS {
                    clear = Some((offset - d, offset + d));
                    continue;
                }
            }
            match backend.common_volume(moved, stat) {
                Ok(v) => match decide_overlap(v, allowance) {
                    Status::Fail => return Status::Fail,
                    Status::Indeterminate => saw_indeterminate = true,
                    Status::Pass => {}
                },
                Err(_) => saw_indeterminate = true,
            }
        }
        if saw_indeterminate {
            Status::Indeterminate
        } else {
            Status::Pass
        }
    })();
    if let Some(mk) = mark {
        let _ = backend.arena_truncate(mk);
    }
    st
}

/// The largest distance (mm) one mesh query reports: a sample apart by this much proves
/// every offset within it clear, which skips several samples of the grid at once.
const MESH_DISTANCE_CAP_MM: f64 = 16.0;

/// The mesh half of one straight sweep ([`mesh_sweep_plan`]).
#[derive(Clone, Debug, PartialEq)]
enum MeshSweep {
    /// A sample is a proven collision: the sweep fails.
    Fail,
    /// No proven collision: the offsets the meshes left undecided, for the kernel (the
    /// deepest first, then the rest in sweep order; none = clear), and whether some sample
    /// was not even posable (non-finite).
    Pending {
        offsets: Vec<f64>,
        indeterminate: bool,
    },
}

/// The box gate and the sample window of a sweep (see [`sweep_pair`]); `None` when the
/// boxes are provably apart at every sample.
#[allow(clippy::type_complexity)]
fn gate_window<'a>(
    mbox: Option<&'a BBox>,
    sbox: Option<&'a BBox>,
    axis: [f64; 3],
    retraction: f64,
    samples: usize,
) -> Option<(Option<(&'a BBox, &'a BBox)>, std::ops::Range<usize>)> {
    let gate = match (mbox, sbox) {
        (Some(a), Some(b)) if retraction.is_finite() && axis.iter().all(|x| x.is_finite()) => {
            Some((a, b))
        }
        _ => None,
    };
    let window = match gate {
        None => 0..samples,
        Some((a, b)) => sweep_window(a, b, axis, retraction, samples)?,
    };
    Some((gate, window))
}

/// [`sweep_pair`] judged on the bodies' COLLISION MESHES ([`crate::collide::judge`]) —
/// PURE (no kernel), so many run in parallel: the same sample grid, window and box gate; a
/// sample whose meshes are apart by `d` proves every offset within `d` of it clear; a
/// contact within the band passes; a proven collision fails the sweep. An undecided sample
/// is returned for the kernel — measured only when the sweep has no proven collision, since
/// any failing sample fails it (the verdict is the same either way).
///
/// The samples are read in sweep order, one after the other, exactly as one scan reads
/// them; only their JUDGING runs ahead ([`judged_ahead`]): up to `ahead` of the next samples
/// the scan will judge are judged together, then read in order. A judgement is pure, so a
/// sample judged ahead reads exactly as one judged when the scan reaches it; one the scan
/// then skips (a sample read before it proved it clear) or never reaches (the sweep failed
/// first) is dropped. `ahead = 1` judges each sample when the scan reaches it.
#[allow(clippy::too_many_arguments)]
fn mesh_sweep_plan(
    mi: &crate::collide::MeshInstance,
    si: &crate::collide::MeshInstance,
    mbox: Option<&BBox>,
    sbox: Option<&BBox>,
    axis: [f64; 3],
    retraction: f64,
    samples: usize,
    excused: bool,
    allowance: f64,
    ahead: usize,
) -> MeshSweep {
    use crate::collide::{Quick, Verdict};
    let Some((gate, window)) = gate_window(mbox, sbox, axis, retraction, samples) else {
        return MeshSweep::Pending {
            offsets: Vec::new(),
            indeterminate: false,
        };
    };
    // The samples the scan judges unless one read before proves them clear: posable (one
    // that is not leaves the sweep indeterminate), not the excused seat, not apart by the
    // box gate — none of which depends on what the scan has read.
    let mut indeterminate = false;
    let mut scan: Vec<(usize, f64)> = Vec::new();
    for s in window {
        let offset = sample_offset(retraction, samples, s);
        if !offset.is_finite() {
            indeterminate = true;
            continue;
        }
        if offset == 0.0 && excused {
            continue;
        }
        if let Some((a, b)) = gate {
            if box_separation(&shifted_box(a, axis, offset), b).is_some() {
                continue;
            }
        }
        scan.push((s, offset));
    }
    let posed = |offset: f64| {
        mi.moved(&crate::assembly::Transform::translation(
            axis[0] * offset,
            axis[1] * offset,
            axis[2] * offset,
        ))
    };
    let quick = |offset: f64| {
        crate::collide::judge_quick(&posed(offset), si, allowance, MESH_DISTANCE_CAP_MM)
    };
    let proof = |offset: f64| {
        crate::collide::judge(&posed(offset), si, allowance, MESH_DISTANCE_CAP_MM)
            == Verdict::Collide
    };
    let cleared = |clear: Option<(f64, f64)>, offset: f64| {
        clear.is_some_and(|(lo, hi)| offset > lo && offset < hi)
    };
    let mut clear: Option<(f64, f64)> = None;
    // Deeper than the band, not yet proven: (sample index, how deep, offset).
    let mut deep: Vec<(usize, f64, f64)> = Vec::new();
    let mut attempts = 0usize;
    let mut tried: Vec<usize> = Vec::new();
    let mut offsets: Vec<f64> = Vec::new();
    let mut next = 0;
    let mut width = 1usize;
    // The gap the last sample read proved (none after any other verdict).
    let mut gap: Option<f64> = None;
    while next < scan.len() {
        // The next `width` samples the scan will judge, as far as it can be told now: outside
        // the stretch proven clear so far, each one judged ahead expected to prove the last
        // gap again (a guess: a sample the scan then skips is dropped, one it judges that was
        // not judged ahead starts the next round).
        let mut picks: Vec<usize> = Vec::new();
        let mut expected = clear;
        for (j, &(_, offset)) in scan.iter().enumerate().skip(next) {
            if picks.len() == width {
                break;
            }
            if cleared(expected, offset) {
                continue;
            }
            picks.push(j);
            if let Some(d) = gap {
                expected = Some((offset - d, offset + d));
            }
        }
        let end = picks.last().map_or(scan.len(), |&j| j + 1);
        let mut judged: Vec<Option<Quick>> = vec![None; end - next];
        for (j, q) in picks.iter().zip(judged_ahead(&picks, |j| quick(scan[j].1))) {
            judged[j - next] = Some(q);
        }
        // The scan's reading of them, in order. A sample it judges that was not judged
        // ahead (a stretch proven clear before the round, no longer the last one) starts
        // the next round.
        let mut stop = end;
        for j in next..end {
            let (s, offset) = scan[j];
            if cleared(clear, offset) {
                continue;
            }
            let Some(q) = judged[j - next] else {
                stop = j;
                break;
            };
            gap = None;
            match q {
                Quick::Done(Verdict::Apart(d)) => {
                    // `d` is the REAL solids' gap (the judge subtracts both meshes'
                    // deviations from the meshes' gap): a translation shorter than it
                    // cannot close it.
                    if d > SWEEP_CLEAR_EPS {
                        clear = Some((offset - d, offset + d));
                        gap = Some(d);
                    }
                }
                Quick::Done(Verdict::Touch) => {}
                Quick::Done(Verdict::Collide) => return MeshSweep::Fail,
                Quick::Done(Verdict::Unsure) => offsets.push(offset),
                Quick::Deep(depth) => {
                    // A deep pose is proven at once (a part driven into another); a
                    // shallower one waits — the sweep's deepest is proven first.
                    if depth > MESH_PROVE_AT_ONCE_MM && attempts < MESH_PROOF_ATTEMPTS {
                        attempts += 1;
                        if proof(offset) {
                            return MeshSweep::Fail;
                        }
                        tried.push(s);
                    }
                    deep.push((s, depth, offset));
                }
            }
        }
        next = stop;
        width = width.saturating_mul(2).min(ahead.max(1));
    }
    // The deep poses, deepest first: the first proven collision fails the sweep. A pose
    // that cannot be proven — a thin overlap — rarely has a provable shallower neighbour,
    // so after a few failed proofs the rest go to the kernel. The proofs still allowed are
    // the first ones not tried yet; any one proven fails the sweep, so they are tried
    // together when judging runs ahead.
    deep.sort_by(|x, y| y.1.total_cmp(&x.1).then(x.0.cmp(&y.0)));
    let proofs: Vec<f64> = deep
        .iter()
        .filter(|(s, _, _)| !tried.contains(s))
        .take(MESH_PROOF_ATTEMPTS.saturating_sub(attempts))
        .map(|&(_, _, o)| o)
        .collect();
    let proven = if ahead > 1 {
        judged_ahead(&proofs, proof).contains(&true)
    } else {
        proofs.iter().any(|&o| proof(o))
    };
    if proven {
        return MeshSweep::Fail;
    }
    // The kernel's samples, the deepest first (any failing one fails the sweep, so the
    // order only decides how soon), then the undecided ones in sweep order.
    let mut out: Vec<f64> = deep.iter().map(|&(_, _, o)| o).collect();
    out.extend(offsets);
    MeshSweep::Pending {
        offsets: out,
        indeterminate,
    }
}

/// `judge` of each of `items`, in their order — in parallel when there is more than one
/// (each judgement is pure, so the results are the serial ones whatever the threads).
fn judged_ahead<T: Sync + Copy, R: Send>(items: &[T], judge: impl Fn(T) -> R + Sync) -> Vec<R> {
    use rayon::prelude::*;
    if items.len() > 1 {
        items.par_iter().map(|&x| judge(x)).collect()
    } else {
        items.iter().map(|&x| judge(x)).collect()
    }
}

/// At most this many samples of one mesh sweep judged together ([`mesh_sweep_plan`]).
const MESH_AHEAD_MAX: usize = 16;

/// At most this many proofs of an overlap per mesh sweep ([`mesh_sweep_plan`]).
const MESH_PROOF_ATTEMPTS: usize = 2;

/// A pose reaching deeper than this (mm) is proven at once ([`mesh_sweep_plan`]): a part
/// driven that far into another almost always proves its overlap, which ends the sweep.
const MESH_PROVE_AT_ONCE_MM: f64 = 1.0;

/// The kernel half of a mesh sweep: each undecided `offset` of `moving` along `axis`
/// measured against `stat` exactly as the reference sweep measures a sample, read in the
/// given order (a failing one stops: any failing sample fails the sweep). The samples are
/// INDEPENDENT queries on the clipped bodies ([`clip_for_offsets`], [`offset_queries`]), so
/// the backend measures them together ([`GeometryBackend::pair_queries_until`], each answer
/// the serial call's bit for bit, none after the first failing one read).
fn resolve_offsets(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    axis: [f64; 3],
    offsets: &[f64],
    stat: Handle,
    allowance: f64,
) -> Status {
    if offsets.is_empty() {
        return Status::Pass;
    }
    crate::collide::stats::bump(&crate::collide::stats::KERNEL);
    let t0 = std::time::Instant::now();
    let mark = backend.arena_mark();
    let (moving, stat) = clip_for_offsets(backend, moving, axis, offsets, stat);
    let queries: Vec<crate::geom::PairQuery> =
        offset_queries(moving, axis, offsets, stat).collect();
    let answers = backend.pair_queries_until(&queries, &|a| sample_fails(a, allowance));
    // Every answer the reading needs is there (the batch answers each one up to the first
    // failing sample); a missing one would be an unmeasured sample — never a silent pass.
    let st = offsets_verdict(&answers, allowance).unwrap_or(Status::Indeterminate);
    let _ = backend.arena_truncate(mark);
    if std::env::var("DATUM_MESH_DEBUG").is_ok_and(|v| v == "1") {
        eprintln!(
            "[mesh-kernel] {} of {} samples measured -> {st:?} in {:.3} s (moving {}, static {}, axis {:?})",
            answers.iter().flatten().count(),
            offsets.len(),
            t0.elapsed().as_secs_f64(),
            moving.0,
            stat.0,
            axis
        );
    }
    st
}

/// Whether a sample's answer ([`offset_queries`]) fails its sweep at `allowance` — the
/// serial loop's stop.
fn sample_fails(answer: &crate::geom::PairAnswer, allowance: f64) -> bool {
    matches!(answer.first, Ok(v) if decide_overlap(v, allowance) == Status::Fail)
}

/// The kernel queries of [`resolve_offsets`]: per offset (in order), the common volume of
/// `moving` LOCATED there — exactly as [`translate_sample`] locates it, the seat (`0`)
/// unplaced — with `stat`.
fn offset_queries(
    moving: Handle,
    axis: [f64; 3],
    offsets: &[f64],
    stat: Handle,
) -> impl Iterator<Item = crate::geom::PairQuery> + '_ {
    offsets.iter().map(move |&offset| crate::geom::PairQuery {
        a: moving,
        a_at: (offset != 0.0).then_some(crate::geom::Placement {
            axis: [0.0; 3],
            angle: 0.0,
            trans: [axis[0] * offset, axis[1] * offset, axis[2] * offset],
        }),
        b: stat,
        b_at: None,
        measure: crate::geom::PairMeasure::CommonVolume,
    })
}

/// The verdict of [`resolve_offsets`]' samples from their answers, read in order as the serial
/// loop reads its calls: the first failing sample fails; an unmeasurable one (a placement or
/// boolean error, a value in the band) leaves at best `Indeterminate`. `None` when an answer
/// the reading reaches is missing (left unmeasured by a batch that stopped before it).
fn offsets_verdict(answers: &[Option<crate::geom::PairAnswer>], allowance: f64) -> Option<Status> {
    let mut saw_indeterminate = false;
    for answer in answers {
        match answer.as_ref()?.first {
            Ok(v) => match decide_overlap(v, allowance) {
                Status::Fail => return Some(Status::Fail),
                Status::Indeterminate => saw_indeterminate = true,
                Status::Pass => {}
            },
            Err(_) => saw_indeterminate = true,
        }
    }
    Some(if saw_indeterminate {
        Status::Indeterminate
    } else {
        Status::Pass
    })
}

/// The bodies [`resolve_offsets`] measures at `offsets`: `moving` and `stat` CLIPPED to where
/// they can meet there ([`clip_boxes`], [`clip_bodies`]; new shapes in the arena: the caller
/// truncates).
fn clip_for_offsets(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    axis: [f64; 3],
    offsets: &[f64],
    stat: Handle,
) -> (Handle, Handle) {
    let [stat_box, moving_box] = clip_boxes(backend, moving, axis, offsets, stat);
    let mut clips = Vec::with_capacity(2);
    clips.extend(stat_box.map(|b| (stat, b)));
    clips.extend(moving_box.map(|b| (moving, b)));
    let mut clipped = clip_bodies(backend, &clips).into_iter();
    let stat = stat_box.and_then(|_| clipped.next()).unwrap_or(stat);
    let moving = moving_box.and_then(|_| clipped.next()).unwrap_or(moving);
    (moving, stat)
}

/// The boxes [`clip_for_offsets`] cuts `stat` and `moving` down to at `offsets`, in that
/// order (`None`: that body is measured whole). Both bodies CLIPPED to where they can meet
/// at these offsets (as the reference sweep clips them): every sampled pose of the moving
/// body lies inside the static one's clip box, and no point of the moving body outside its
/// own clip box comes within the margin of the static box — so each common volume is
/// exactly the unclipped one, and the kernel works on the part of a big body that can
/// matter. A body is clipped only where that leaves well under a quarter of its box.
fn clip_boxes(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    axis: [f64; 3],
    offsets: &[f64],
    stat: Handle,
) -> [Option<BBox>; 2] {
    let mut out = [None; 2];
    if let (Some(a), Some(b)) = (member_box(backend, moving), member_box(backend, stat)) {
        let m = SWEEP_CLIP_MARGIN_MM;
        let (t_lo, t_hi) = offsets
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &t| {
                (lo.min(t), hi.max(t))
            });
        let (s0, s1) = (shifted_box(&a, axis, t_lo), shifted_box(&a, axis, t_hi));
        let col = BBox {
            min: std::array::from_fn(|k| s0.min[k].min(s1.min[k]) - m),
            max: std::array::from_fn(|k| s0.max[k].max(s1.max[k]) + m),
        };
        let span = |k: usize| {
            let (u, v) = (-t_lo * axis[k], -t_hi * axis[k]);
            (u.min(v), u.max(v))
        };
        let near = BBox {
            min: std::array::from_fn(|k| (b.min[k] - m + span(k).0).max(a.min[k])),
            max: std::array::from_fn(|k| (b.max[k] + m + span(k).1).min(a.max[k])),
        };
        let vol = |x: &BBox| {
            (0..3)
                .map(|k| (x.max[k] - x.min[k]).max(0.0))
                .product::<f64>()
        };
        if t_lo.is_finite() && t_hi.is_finite() {
            if vol(&b) > 4.0 * vol(&col) {
                out[0] = Some(col);
            }
            if (0..3).all(|k| near.max[k] > near.min[k]) && vol(&a) > 4.0 * vol(&near) {
                out[1] = Some(near);
            }
        }
    }
    out
}

/// Each `(h, b)` of `clips`, in order: `h` cut down to the box `b` (a kernel intersect with
/// the box), or `h` itself where that clip cannot be built or leaves nothing measurable
/// (then the whole body is measured). The boxes are built first, then every intersect at
/// once ([`GeometryBackend::booleans`]: exactly the shapes of the calls made one by one),
/// each result then checked as built.
fn clip_bodies(backend: &mut impl GeometryBackend, clips: &[(Handle, BBox)]) -> Vec<Handle> {
    let tools: Vec<GeometryResult<Handle>> = clips
        .iter()
        .map(|(_, b)| {
            backend
                .box3(
                    b.max[0] - b.min[0],
                    b.max[1] - b.min[1],
                    b.max[2] - b.min[2],
                )
                .and_then(|bx| backend.translate(bx, b.min[0], b.min[1], b.min[2]))
        })
        .collect();
    let jobs: Vec<(crate::geom::BooleanOp, Handle, Handle)> = clips
        .iter()
        .zip(&tools)
        .filter_map(|((h, _), tool)| {
            Some((crate::geom::BooleanOp::Intersect, *h, *tool.as_ref().ok()?))
        })
        .collect();
    let mut built = backend.booleans(&jobs).into_iter();
    clips
        .iter()
        .zip(&tools)
        .map(|((h, _), tool)| {
            let Some(Ok(c)) = tool.as_ref().ok().and_then(|_| built.next()) else {
                return *h;
            };
            match backend.measure_bbox(c) {
                Ok(cb) if (0..3).all(|k| cb.min[k].is_finite() && cb.max[k] >= cb.min[k]) => c,
                _ => *h,
            }
        })
        .collect()
}

/// A mesh sweep's plan settled: a proven collision fails, else the undecided samples go
/// to the kernel.
fn settle(
    backend: &mut impl GeometryBackend,
    plan: MeshSweep,
    moving: Handle,
    axis: [f64; 3],
    stat: Handle,
    allowance: f64,
    resolves: Option<(SweepFrom, &ResolveMemo)>,
) -> Status {
    match plan {
        MeshSweep::Fail => Status::Fail,
        MeshSweep::Pending {
            offsets,
            indeterminate,
        } => worst(
            match resolves {
                Some((from, memo)) if !offsets.is_empty() => {
                    let key = ResolveKey::of(from, stat, axis, &offsets, allowance);
                    match memo.get(&key) {
                        Some(st) => st,
                        None => {
                            let st =
                                resolve_offsets(backend, moving, axis, &offsets, stat, allowance);
                            memo.set(key, st);
                            st
                        }
                    }
                }
                _ => resolve_offsets(backend, moving, axis, &offsets, stat, allowance),
            },
            if indeterminate {
                Status::Indeterminate
            } else {
                Status::Pass
            },
        ),
    }
}

/// Where the moving body of a pending sweep starts: its own seated handle, or (the second
/// leg of an L-shaped withdrawal) that handle moved `dist` along `axis` first.
#[derive(Clone, Copy, Debug, PartialEq)]
enum SweepStart {
    Seat(Handle),
    Corner {
        base: Handle,
        axis: [f64; 3],
        dist: f64,
    },
}

/// One sweep of a pair with samples left to the kernel.
#[derive(Clone, Debug, PartialEq)]
struct PendingSweep {
    start: SweepStart,
    axis: [f64; 3],
    stat: Handle,
    offsets: Vec<f64>,
    indeterminate: bool,
}

/// The mesh half of one `(moving, candidate, other)` pair verdict ([`LocatedGeom::pair_mesh`]).
#[derive(Clone, Debug, PartialEq)]
enum PairEval {
    /// No sweep collides, on the meshes alone.
    Clear,
    /// A proven collision in this sweep.
    Blocked(SweepKey),
    /// No proven collision; these sweeps' undecided samples are for the kernel.
    Pending(Vec<PendingSweep>),
    /// Not decidable on meshes (a keyed turn, a body without a mesh): the reference pair.
    Exact,
}

/// The kernel half of a [`PairEval::Pending`] pair: its sweeps' undecided samples measured
/// in sweep order (the worst verdict; a failing sample stops).
fn resolve_pending(backend: &mut impl GeometryBackend, sweeps: &[PendingSweep]) -> Status {
    let mut acc = Status::Pass;
    for p in sweeps {
        if p.indeterminate {
            acc = worst(acc, Status::Indeterminate);
        }
        if p.offsets.is_empty() {
            continue;
        }
        let mark = backend.arena_mark();
        let moving = match p.start {
            SweepStart::Seat(h) => Ok(h),
            SweepStart::Corner { base, axis, dist } => translate_sample(backend, base, axis, dist),
        };
        let st = match moving {
            Ok(h) => resolve_offsets(backend, h, p.axis, &p.offsets, p.stat, PRESS_FIT_ALLOWANCE),
            Err(()) => Status::Indeterminate,
        };
        let _ = backend.arena_truncate(mark);
        acc = worst(acc, st);
        if acc == Status::Fail {
            return Status::Fail;
        }
    }
    acc
}

/// `b` translated by `axis * t`.
fn shifted_box(b: &BBox, axis: [f64; 3], t: f64) -> BBox {
    BBox {
        min: [
            b.min[0] + axis[0] * t,
            b.min[1] + axis[1] * t,
            b.min[2] + axis[2] * t,
        ],
        max: [
            b.max[0] + axis[0] * t,
            b.max[1] + axis[1] * t,
            b.max[2] + axis[2] * t,
        ],
    }
}

/// The sample indices (of a `samples`-point sweep from `offset = retraction` down to
/// `0`, see [`sample_offset`]) at which the moving box `mbox`, shifted by
/// `axis * offset`, may come within [`PREFILTER_MARGIN_MM`] of `sbox` — a SUPERSET: every
/// sample outside it is provably apart by the [`box_separation`] test. `None` when no
/// sample can come close (the swept box never nears `sbox`).
///
/// The shifted box moves linearly, so per axis "not apart" is an interval of offsets;
/// their intersection is mapped to sample indices. The interval is computed with the
/// margin widened by a relative slack far above float round-off, and the index range is
/// widened by one sample each way, so rounding can only ADD samples (which the exact
/// per-sample test then decides) — never drop one. The cost is `O(1)`, independent of
/// how far the retraction reaches.
pub(crate) fn sweep_window(
    mbox: &BBox,
    sbox: &BBox,
    axis: [f64; 3],
    retraction: f64,
    samples: usize,
) -> Option<std::ops::Range<usize>> {
    if samples <= 1 || !(retraction.is_finite() && retraction > 0.0) {
        return Some(0..samples);
    }
    let scale = mbox
        .min
        .iter()
        .chain(&mbox.max)
        .chain(&sbox.min)
        .chain(&sbox.max)
        .fold(retraction, |acc, v| acc.max(v.abs()));
    let margin = PREFILTER_MARGIN_MM + 1e-6 * (1.0 + scale);
    let (mut tlo, mut thi) = (0.0_f64, retraction);
    for (k, &d) in axis.iter().enumerate() {
        // Not apart on axis k <=> b_lo <= d*t <= a_hi.
        let a_hi = sbox.max[k] + margin - mbox.min[k];
        let b_lo = sbox.min[k] - margin - mbox.max[k];
        if d == 0.0 {
            if a_hi < 0.0 || b_lo > 0.0 {
                return None;
            }
            continue;
        }
        let (lo, hi) = if d > 0.0 {
            (b_lo / d, a_hi / d)
        } else {
            (a_hi / d, b_lo / d)
        };
        if lo.is_nan() || hi.is_nan() {
            return Some(0..samples);
        }
        tlo = tlo.max(lo);
        thi = thi.min(hi);
    }
    if tlo > thi {
        return None;
    }
    // Sample s sits at t = R (1 - s / L): s(t) = L (1 - t / R), decreasing in t.
    let last = (samples - 1) as f64;
    let from = (last * (1.0 - thi / retraction)).floor() - 1.0;
    let to = (last * (1.0 - tlo / retraction)).ceil() + 1.0;
    if !(from.is_finite() && to.is_finite()) {
        return Some(0..samples);
    }
    let from = from.clamp(0.0, last) as usize;
    let to = to.clamp(0.0, last) as usize;
    Some(from..to + 1)
}

/// ONE `(turning body, static)` pair of [`conservative_twist_clearance`] — the same
/// angular samples, the same per-sample decision — with GATING: the whole turn stays
/// inside the sphere of radius [`crate::joint::reach_from`] about the joint (a rotation
/// about a line through `loc` preserves the distance to `loc`), so a static box farther
/// than that is clear without a boolean; and a sampled angle whose rotated-box hull
/// ([`rotated_box`]) is provably apart from the static box is a proven clear sample.
fn twist_pair(
    backend: &mut impl GeometryBackend,
    body: Handle,
    body_box: Option<&BBox>,
    stat: Handle,
    sbox: Option<&BBox>,
    tw: Twist,
) -> Status {
    let Some(samples) = conservative_sample_count(tw.angle.abs(), tw.step) else {
        return Status::Indeterminate;
    };
    let finite = tw.angle.is_finite() && tw.loc.iter().chain(&tw.axis).all(|v| v.is_finite());
    let gate = match (body_box, sbox) {
        (Some(b), Some(s)) if finite => Some((b, s)),
        _ => None,
    };
    if let Some((b, s)) = gate {
        if ball_apart(tw.loc, crate::joint::reach_from(tw.loc, b), s) {
            return Status::Pass;
        }
    }
    let mut saw_indeterminate = false;
    // The mesh path ([`crate::collide`]): each sampled angle judged on the meshes; only an
    // undecided one is rotated and measured by the kernel.
    let meshes = if crate::collide::enabled() {
        backend
            .collision_mesh(body)
            .and_then(|b| backend.collision_mesh(stat).map(|s| (b, s)))
    } else {
        None
    };
    let mark = meshes.as_ref().map(|_| backend.arena_mark());
    let mut deferred: Vec<f64> = Vec::new();
    let st = (|| {
        for k in 0..samples {
            let phi = if samples <= 1 {
                tw.angle
            } else {
                tw.angle * (k as f64) / ((samples - 1) as f64)
            };
            if !phi.is_finite() {
                saw_indeterminate = true;
                continue;
            }
            if let Some((b, s)) = gate {
                if rotated_box(b, tw.axis, tw.loc, phi)
                    .is_some_and(|rb| box_separation(&rb, s).is_some())
                {
                    continue;
                }
            }
            if let Some((mb, ms)) = &meshes {
                let turn =
                    crate::assembly::Transform::rotation(tw.axis[0], tw.axis[1], tw.axis[2], phi)
                        .map(|r| {
                            crate::assembly::Transform::translation(tw.loc[0], tw.loc[1], tw.loc[2])
                                .compose(&r)
                                .compose(&crate::assembly::Transform::translation(
                                    -tw.loc[0], -tw.loc[1], -tw.loc[2],
                                ))
                        });
                if let Some(turn) = turn {
                    match crate::collide::judge_verdict(
                        &mb.moved(&turn),
                        ms,
                        MOTION_CLEARANCE_ALLOWANCE,
                        1.0,
                    ) {
                        crate::collide::Verdict::Apart(_) | crate::collide::Verdict::Touch => {
                            continue;
                        }
                        crate::collide::Verdict::Collide => return Status::Fail,
                        // Measured by the kernel after the turn, unless a proven collision
                        // decides it first.
                        crate::collide::Verdict::Unsure => {
                            deferred.push(phi);
                            continue;
                        }
                    }
                }
            }
            if let Err(st) = measure_turn(backend, body, stat, tw, phi, &mut saw_indeterminate) {
                return st;
            }
        }
        for phi in std::mem::take(&mut deferred) {
            if let Err(st) = measure_turn(backend, body, stat, tw, phi, &mut saw_indeterminate) {
                return st;
            }
        }
        if saw_indeterminate {
            Status::Indeterminate
        } else {
            Status::Pass
        }
    })();
    if let Some(mk) = mark {
        let _ = backend.arena_truncate(mk);
    }
    st
}

/// One sampled angle of a keyed turn measured by the kernel: `Err(Fail)` stops the sweep;
/// an unmeasurable sample marks it indeterminate.
fn measure_turn(
    backend: &mut impl GeometryBackend,
    body: Handle,
    stat: Handle,
    tw: Twist,
    phi: f64,
    saw_indeterminate: &mut bool,
) -> Result<(), Status> {
    let Ok(rotated) = rotate_about_axis(backend, body, tw.axis, tw.loc, phi) else {
        *saw_indeterminate = true;
        return Ok(());
    };
    match backend.common_volume(rotated, stat) {
        Ok(v) => match decide_overlap(v, MOTION_CLEARANCE_ALLOWANCE) {
            Status::Fail => return Err(Status::Fail),
            Status::Indeterminate => *saw_indeterminate = true,
            Status::Pass => {}
        },
        Err(_) => *saw_indeterminate = true,
    }
    Ok(())
}

/// Whether the sphere of radius `r` about `c` is PROVABLY apart from box `b` (farther
/// than [`PREFILTER_MARGIN_MM`]).
fn ball_apart(c: [f64; 3], r: f64, b: &BBox) -> bool {
    let d2: f64 = (0..3)
        .map(|k| {
            let g = (b.min[k] - c[k]).max(c[k] - b.max[k]).max(0.0);
            g * g
        })
        .sum();
    let gap = d2.sqrt() - r;
    gap.is_finite() && gap > PREFILTER_MARGIN_MM
}

/// A CONSERVATIVE box of `b` rotated by `angle` about the line through `loc` along
/// `axis`: the box of the rotated corners (a rotated box is the hull of its rotated
/// corners), taken over BOTH rotation senses (`±angle`), so it encloses the kernel's
/// rotation whatever its sign convention. `None` for a degenerate axis or a non-finite
/// result (no gating then).
fn rotated_box(b: &BBox, axis: [f64; 3], loc: [f64; 3], angle: f64) -> Option<BBox> {
    let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if !(len.is_finite() && len > 1e-12 && angle.is_finite()) {
        return None;
    }
    let k = [axis[0] / len, axis[1] / len, axis[2] / len];
    let (sin, cos) = angle.sin_cos();
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                let v = [x - loc[0], y - loc[1], z - loc[2]];
                let kv = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
                let kxv = [
                    k[1] * v[2] - k[2] * v[1],
                    k[2] * v[0] - k[0] * v[2],
                    k[0] * v[1] - k[1] * v[0],
                ];
                for sense in [1.0, -1.0] {
                    for i in 0..3 {
                        // Rodrigues: v cos + (k x v) sin + k (k.v)(1 - cos).
                        let p =
                            v[i] * cos + kxv[i] * sin * sense + k[i] * kv * (1.0 - cos) + loc[i];
                        lo[i] = lo[i].min(p);
                        hi[i] = hi[i].max(p);
                    }
                }
            }
        }
    }
    trusted_box(&BBox { min: lo, max: hi })
}

/// The order list with the ground (member `0`) dropped — the parts that were
/// INSERTED, for the human detail line (the ground is placed, not inserted).
fn order_excluding_ground(order: &[usize]) -> Vec<usize> {
    order.iter().copied().filter(|&m| m != 0).collect()
}

/// A human-readable "found order" detail line.
fn order_detail(inserted: &[usize]) -> String {
    if inserted.is_empty() {
        "a collision-free insertion order exists (only the ground part)".to_string()
    } else {
        format!(
            "a collision-free insertion order exists: place the ground, then insert parts {}",
            member_list(inserted)
        )
    }
}

/// Render a member-index list as `#a, #b, #c` (deterministic, ascending input
/// order preserved).
fn member_list(members: &[usize]) -> String {
    members
        .iter()
        .map(|m| format!("#{m}"))
        .collect::<Vec<_>>()
        .join(", ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::{build_graph, solve};
    use crate::geom::{GeometryBackend, GeometryResult, StubBackend};
    use crate::pipeline::compile;

    /// A plate glued on a base and an imported cube glued on the plate; `EXTRA` makes the
    /// design a mechanism design (`""`: none).
    const GLUED_IMPORT: &str = r#"
        struct S { d: Length }
        import_geometry cube "vendor/cube.step";
        fn main() {
            process fdm;
            let base = box(60mm, 40mm, 10mm);
            let plate = box(20mm, 20mm, 4mm);
            provide(base.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 20mm, 10mm, 10mm));
            provide(plate.bottom, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z()));
            provide(plate.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 0mm, 0mm, 4mm));
            provide(cube.seat, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z()));
            glue(base.top, plate.bottom);
            glue(plate.top, cube.seat);
            EXTRA
            let demo = assembly(base, plate, cube);
            emit demo;
        }
    "#;

    // Value: protects=a design without printed screws or mechanism joints keeps its historical
    // insertion search: an imported solid there is a member of the order and an obstacle, while
    // a mechanism design (imports are references by default) and a `reference(…)` leave it out;
    // fails_when=every import is environment geometry, so a legacy located design's glued-in
    // import is dropped from the search (missing from the order, never an obstacle);
    // why_new=imports became references with the mechanism connectors, ungated; seam=none;
    // no_claim=the search itself (the CLI test runs it on the kernel)
    #[test]
    fn an_import_is_environment_only_in_a_mechanism_design() {
        let legacy = compile(&GLUED_IMPORT.replace("EXTRA", ""));
        assert!(legacy.accepted(), "{:?}", legacy.diagnostics);
        let d = legacy.design.unwrap();
        let g = build_graph(&d);
        assert!(
            d.is_reference(g.parts[2].shape),
            "an import is a reference by default"
        );
        assert!(
            !d.is_environment(g.parts[2].shape),
            "but a legacy design keeps it in the search"
        );
        assert!(!d.is_environment(g.parts[1].shape));

        let pivot = "provide(base.pin, S { d: 1mm }, move(cylinder(1mm, 2mm, datum_z()), 50mm, 30mm, 10mm));
                     let lever = box(4mm, 4mm, 2mm);
                     provide(lever.bore, S { d: 1.4mm }, cylinder(1.4mm, 2mm, datum_z()));
                     pivot(base.pin, lever.bore);";
        // The lever is a member (a pivot to a part left out of the assembly is E0368).
        let mech = compile(&GLUED_IMPORT.replace("EXTRA", pivot).replace(
            "assembly(base, plate, cube)",
            "assembly(base, plate, cube, lever)",
        ));
        assert!(mech.accepted(), "{:?}", mech.diagnostics);
        let d = mech.design.unwrap();
        assert!(crate::mounting::applies(&d));
        let g = build_graph(&d);
        assert!(
            d.is_environment(g.parts[2].shape),
            "a mechanism design leaves the import out"
        );

        let marked = compile(&GLUED_IMPORT.replace("EXTRA", "").replace(
            "let plate = box(20mm, 20mm, 4mm);",
            "let plate = reference(box(20mm, 20mm, 4mm));",
        ));
        assert!(marked.accepted(), "{:?}", marked.diagnostics);
        let d = marked.design.unwrap();
        let g = build_graph(&d);
        assert!(
            d.is_environment(g.parts[1].shape),
            "a `reference(…)` is environment in any design"
        );
    }

    /// The prefill batches stop at the diagonal tier and grow again from it, covering every
    /// slot exactly once (work order only: the replay decides in slot order).
    #[test]
    fn prefill_batches_never_cross_into_the_diagonal_tier() {
        for tier in [0usize, 1, 5, 24, 30, 31, 62, 70] {
            let kmax = tier + 40;
            let mut covered = vec![0u32; kmax];
            for k in 0..kmax {
                if let Some(b) = tier_batch(k, tier) {
                    assert_eq!(b.start, k);
                    let end = b.end.min(kmax);
                    assert!(
                        k >= tier || end <= tier,
                        "tier {tier}: batch {k}..{end} crosses it"
                    );
                    for c in &mut covered[k..end] {
                        *c += 1;
                    }
                }
            }
            assert!(covered.iter().all(|&c| c == 1), "tier {tier}: {covered:?}");
        }
    }

    fn design_of(src: &str) -> Design {
        let result = compile(src);
        assert!(
            result.accepted(),
            "front end rejected the program: {:?}",
            result.diagnostics
        );
        result.design.expect("a compiled program yields an IR")
    }

    /// A simple two-plate bolted stack — the canonical assemblable case. Plate `a`
    /// is the ground; plate `b` stacks flush on top along `+Z`. Inserting `b`
    /// straight down onto `a` is collision-free.
    const BOLTED: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() { emit bolted(); }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(40.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            provide(body.left,  Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn bolted() -> Solid {
            let a = plate();
            let b = plate();
            let s1 = cap_screw(M8, 40);
            let s2 = cap_screw(M8, 40);
            bolt(a.inner, b.inner, s1);
            bolt(a.left,  b.left,  s2);
            return union(a, b);
        }
    "#;

    /// A three-plate stack: `a` (ground), `b` on top of `a`, `c` on top of `b`. A
    /// valid order exists (a, then b, then c). Exercises a multi-step greedy order.
    const STACK_3: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() { emit stack(); }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(40.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            provide(body.left,  Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn stack() -> Solid {
            let a = plate();
            let b = plate();
            let c = plate();
            let s1 = cap_screw(M8, 40);
            let s2 = cap_screw(M8, 40);
            let s3 = cap_screw(M8, 40);
            let s4 = cap_screw(M8, 40);
            bolt(a.inner, b.inner, s1);
            bolt(a.left,  b.left,  s2);
            bolt(b.inner, c.inner, s3);
            bolt(b.left,  c.left,  s4);
            return union(a, b, c);
        }
    "#;

    /// A gear pair (no bolted joints). The second gear seats next to the first at the
    /// mesh center distance (`+X`); inserting it straight DOWN `+Z` never crosses the
    /// first gear, so an order exists.
    const GEAR_PAIR: &str = r#"
        struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn main() { emit gear_pair(); }
        fn gear(module: Length, teeth: Count, pa: Angle) -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(module * teeth, 6.0mm, axis);
            provide(blank.axis, GearMesh { module: module, pa: pa, teeth: teeth });
            return blank;
        }
        fn gear_pair(module: Length = 2.0mm, pa: Angle = 20deg) -> Solid {
            let g1 = gear(module, 17, pa);
            let g2 = gear(module, 31, pa);
            connect(mesh(g1), mesh(g2));
            return union(g1, g2);
        }
    "#;

    /// A shaft-in-bore PRESS FIT: a `seat` (the bored ground) and a `pin` joined by a
    /// COAXIAL connector. The pin overlaps the seat AT THE SEAT by design (the
    /// intended shaft-in-bore overlap), but its retracted approach must be clear — a
    /// pin too wide to enter the bore mouth fouls the seat on the way in. Used to
    /// exercise the narrowed coaxial-seat exclusion (seat sample excused; retracted
    /// samples still tested).
    const PRESSED: &str = r#"
        struct Bore  { d: Length, fit: FitClass }
        struct Shaft { d: Length, fit: FitClass }
        fn main() { emit pressed(); }
        fn seat() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(20.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H7 });
            return body;
        }
        fn pin() -> Solid {
            let axis: Axis = datum_z();
            let body = cylinder(8.0mm, 12.0mm, axis);
            provide(body.axis, Shaft { d: 8.0mm, fit: g6 });
            return body;
        }
        fn pressed() -> Solid {
            let a = seat();
            let b = pin();
            connect(a.inner, b.axis);
            return union(a, b);
        }
    "#;

    /// A scriptable backend: the real lowering path runs (placements + handles built
    /// exactly as in production), but `common_volume` returns a SCRIPTED value so the
    /// insertion DECISION logic is exercised without OCCT. Mirrors the collision /
    /// accessibility checks' `FakeBackend`.
    struct FakeBackend {
        inner: StubBackend,
        common_volume: f64,
    }
    impl FakeBackend {
        fn with_common_volume(v: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                common_volume: v,
            }
        }
    }
    impl GeometryBackend for FakeBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            self.inner.rotate(h, ax, ay, az, angle)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(self.common_volume)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// A backend that scripts `common_volume` BY THE TRANSLATE depth of its first
    /// argument: a sample whose `+Z` offset is above `clear_below` reads as clear
    /// (overlap 0), and a sample at/below it reads as the scripted `seated_volume`.
    /// This lets a test make a part COLLIDE only near the seat (a real interference
    /// the straight-down insertion cannot avoid) without a kernel. The depth is
    /// recovered from the recorded `StubNode::Translate` chain.
    struct DepthBackend {
        inner: StubBackend,
        clear_above: f64,
        seated_volume: f64,
    }
    impl DepthBackend {
        fn new(clear_above: f64, seated_volume: f64) -> Self {
            DepthBackend {
                inner: StubBackend::new(),
                clear_above,
                seated_volume,
            }
        }
        /// The cumulative `+Z` translation a handle carries, by walking the recorded
        /// translate chain (every placement here is a pure `+Z` translation).
        fn z_of(&self, mut h: Handle) -> f64 {
            use crate::geom::StubNode;
            let mut z = 0.0;
            let mut guard = 1024;
            while guard > 0 {
                guard -= 1;
                match self.inner.node(h) {
                    Some(StubNode::Translate { inner, dz, .. }) => {
                        z += *dz;
                        h = *inner;
                    }
                    _ => break,
                }
            }
            z
        }
    }
    impl GeometryBackend for DepthBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, _b: Handle) -> GeometryResult<f64> {
            // The candidate is the FIRST argument: the higher its +Z, the more
            // retracted it is. It is clear while above `clear_above`, and collides
            // once it descends to/below it (a near-seat interference).
            let z = self.z_of(a);
            if z > self.clear_above {
                Ok(0.0)
            } else {
                Ok(self.seated_volume)
            }
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// A backend that scripts a collision only within a THIN +Z BAND `[lo, hi]` of the
    /// candidate's cumulative offset — modeling a NON-PRISMATIC obstruction the part
    /// crosses for only part of its travel. A coarse fixed sweep can step OVER such a
    /// band; the bounded-step sweep must land a sample inside it. The depth is the
    /// first argument's cumulative +Z translation (the candidate), recovered from the
    /// recorded `StubNode::Translate` chain.
    struct BandBackend {
        inner: StubBackend,
        band_lo: f64,
        band_hi: f64,
        band_volume: f64,
    }
    impl BandBackend {
        fn new(band_lo: f64, band_hi: f64, band_volume: f64) -> Self {
            BandBackend {
                inner: StubBackend::new(),
                band_lo,
                band_hi,
                band_volume,
            }
        }
        fn z_of(&self, mut h: Handle) -> f64 {
            use crate::geom::StubNode;
            let mut z = 0.0;
            let mut guard = 1024;
            while guard > 0 {
                guard -= 1;
                match self.inner.node(h) {
                    Some(StubNode::Translate { inner, dz, .. }) => {
                        z += *dz;
                        h = *inner;
                    }
                    _ => break,
                }
            }
            z
        }
    }
    impl GeometryBackend for BandBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, _b: Handle) -> GeometryResult<f64> {
            let z = self.z_of(a);
            if z >= self.band_lo && z <= self.band_hi {
                Ok(self.band_volume)
            } else {
                Ok(0.0)
            }
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// A backend that reports an overlap ONLY at the SEATED sample (the candidate's
    /// cumulative `+Z` ~ 0) and clear at every retracted sample — modeling a properly
    /// fitting shaft that overlaps its bore only once seated (the intended shaft-in-
    /// bore overlap). A coaxial mate must EXCUSE this seat overlap (=> Ordered).
    struct SeatOnlyBackend {
        inner: StubBackend,
        seated_volume: f64,
    }
    impl SeatOnlyBackend {
        fn new(seated_volume: f64) -> Self {
            SeatOnlyBackend {
                inner: StubBackend::new(),
                seated_volume,
            }
        }
        fn z_of(&self, mut h: Handle) -> f64 {
            use crate::geom::StubNode;
            let mut z = 0.0;
            let mut guard = 1024;
            while guard > 0 {
                guard -= 1;
                match self.inner.node(h) {
                    Some(StubNode::Translate { inner, dz, .. }) => {
                        z += *dz;
                        h = *inner;
                    }
                    _ => break,
                }
            }
            z
        }
    }
    impl GeometryBackend for SeatOnlyBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, _b: Handle) -> GeometryResult<f64> {
            // Overlap only when the candidate is at (or essentially at) the seat.
            let z = self.z_of(a);
            if z.abs() < 1e-9 {
                Ok(self.seated_volume)
            } else {
                Ok(0.0)
            }
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// A backend that MEASURES a fixed `bounding_extent` (a scripted span) for any
    /// handle, delegating everything else to the stub — models a real kernel that CAN
    /// measure an imported solid's axial extent, so the retraction fix can read a
    /// member height that has no IR value. `common_volume` stays clear (0.0).
    struct ExtentBackend {
        inner: StubBackend,
        extent: f64,
    }
    impl ExtentBackend {
        fn new(extent: f64) -> Self {
            ExtentBackend {
                inner: StubBackend::new(),
                extent,
            }
        }
    }
    impl GeometryBackend for ExtentBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
        ) -> GeometryResult<f64> {
            // A real kernel CAN measure the span — return the scripted extent regardless
            // of direction (the retraction reads the +Z span).
            Ok(self.extent)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// A one-member graph + solved pose + placements whose single part is an IMPORTED
    /// solid ([`crate::ir::ShapeKind::ImportedSolid`], so `shape_height` is `None`),
    /// seated at the origin. The scaffolding the two retraction-fix tests share: it
    /// isolates [`retraction_offset`]'s imported-member path (an on-axis primitive would
    /// never reach the measured-extent fallback). The placed handle is a stub box so a
    /// measuring backend has something to resolve.
    fn imported_member_scaffold(
        backend: &mut impl GeometryBackend,
    ) -> (Design, AssemblyGraph, SolveResult, Placements) {
        let mut d = Design::default();
        let span = crate::span::Span::new(0, 0);
        let imported = d.add_shape(
            crate::ir::ShapeKind::ImportedSolid {
                asset: crate::ir::AssetId(0),
            },
            span,
            Vec::new(),
        );
        let graph = AssemblyGraph {
            parts: vec![crate::assembly::SubPart {
                shape: imported,
                index: 0,
            }],
            edges: Vec::new(),
            dangling: Vec::new(),
        };
        let solved = SolveResult {
            placements: vec![Some(crate::assembly::Transform {
                rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                trans: [0.0, 0.0, 0.0],
            })],
            ..SolveResult::default()
        };
        // A concrete placed handle for the imported member (a stub box the measuring
        // backend resolves; its identity is irrelevant to the scripted span).
        let handle = backend.box3(1.0, 1.0, 1.0).expect("stub builds a box");
        let placements: Placements = vec![(imported, handle)];
        (d, graph, solved, placements)
    }

    #[test]
    fn imported_member_retraction_uses_a_measured_extent_not_zero() {
        // An imported member has NO IR-readable height (shape_height -> None). Before the
        // fix its height was silently under-counted as 0.0, so the retracted start could
        // sit too low (the UNSAFE direction). Now the standoff is driven by the MEASURED
        // bounding extent: for a member of measured height H seated at z=0 the offset is
        // extent(=H) + tallest_height(=H) + margin = 2H + margin — strictly larger than
        // the old margin-only value.
        let measured_h = 30.0;
        let mut b = ExtentBackend::new(measured_h);
        let (d, g, s, placements) = imported_member_scaffold(&mut b);
        let r = retraction_offset(&d, &g, &s, &placements, &mut b)
            .expect("a measurable imported member has a defined retraction");
        let expected = 2.0 * measured_h + RETRACTION_MARGIN_MM;
        assert!(
            (r - expected).abs() < 1e-9,
            "retraction must use the measured extent: got {r}, expected {expected}"
        );
        // And it is strictly greater than the old silent-0.0 under-count (margin only).
        assert!(
            r > RETRACTION_MARGIN_MM,
            "the measured standoff must exceed the margin-only under-count"
        );
    }

    #[test]
    fn an_unmeasurable_imported_member_height_is_indeterminate_not_zero() {
        // Same imported member, but the backend CANNOT measure (the dependency-free stub
        // errors on bounding_extent). A genuinely-unknowable height must route to None
        // (=> the caller's Indeterminate), NEVER a fabricated 0.0 that would under-count
        // the retraction and risk a false "clear".
        let mut b = StubBackend::new();
        let (d, g, s, placements) = imported_member_scaffold(&mut b);
        let r = retraction_offset(&d, &g, &s, &placements, &mut b);
        assert!(
            r.is_none(),
            "an unmeasurable imported-member height must be Indeterminate, not 0.0: {r:?}"
        );
    }

    /// Run the full insertion-order search on `src` with `backend`.
    fn order(src: &str, backend: &mut impl GeometryBackend) -> InsertionOrder {
        let d = design_of(src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        solve_order(&d, &g, &s, backend)
    }

    // ---- the hardware ------------------------------------------------------

    /// Everything is measured and apart but for the bolt: its shank (a cylinder of its nominal
    /// diameter and length) cannot be built, or its tool room cannot.
    struct NoBolt {
        inner: FakeBackend,
        fails: fn(f64, f64) -> bool,
        /// How much material is under its head (`None`: the kernel cannot measure it).
        under_head: Option<f64>,
    }
    impl NoBolt {
        /// Whether `h` is what a body shares with the ring under the head, and not with a full
        /// disc about the bolt's line.
        fn is_under_the_head(&self, h: Handle) -> bool {
            match self.inner.inner.node(h) {
                Some(crate::geom::StubNode::Intersect { b, .. }) => self.is_under_the_head(*b),
                Some(crate::geom::StubNode::Translate { inner, .. }) => {
                    self.is_under_the_head(*inner)
                }
                Some(crate::geom::StubNode::Cut { .. }) => true,
                _ => false,
            }
        }
    }
    impl GeometryBackend for NoBolt {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            if (self.fails)(d, h) {
                return Err(GeometryError::new("no such cylinder"));
            }
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            self.inner.rotate(h, ax, ay, az, angle)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn measure_bbox(&mut self, _h: Handle) -> GeometryResult<BBox> {
            Ok(BBox {
                min: [0.0; 3],
                max: [1.0; 3],
            })
        }
        fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.inner.intersect(a, b)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            match self.inner.inner.node(h) {
                Some(crate::geom::StubNode::Intersect { .. }) if self.is_under_the_head(h) => self
                    .under_head
                    .ok_or_else(|| GeometryError::new("no volume")),
                Some(crate::geom::StubNode::Intersect { .. }) => Ok(1.0),
                _ => self.inner.volume(h),
            }
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// Two plates and the bolt between them, all in their places.
    const LOCATED: &str = r#"
        struct Hole { d: Length }
        fn main() { emit clamped(); }
        fn clamped() -> Part {
            let z: Axis = datum_z();
            let base = cylinder(40.0mm, 6.0mm, z);
            let lid = move(cylinder(40.0mm, 6.0mm, z), 0mm, 0mm, 6mm);
            let spot = move(cylinder(2.0mm, 1.0mm, z), 0mm, 0mm, 6mm);
            bolt(provide(base.h, Hole { d: 4mm }, spot), provide(lid.h, Hole { d: 4mm }, spot), cap_screw(M4, 10));
            return assembly(base, lid);
        }
    "#;

    // Value: protects=a bolt nobody could build or measure is INDETERMINATE and named, never an
    // order that leaves it out; fails_when=an unmeasured item is dropped and the parts' order is
    // reported ORDERED; why_new=the bolts are items of the order now; seam=a backend that
    // builds everything but the bolt; no_claim=a real kernel's failures.
    #[test]
    fn unmeasured_hardware_is_indeterminate_never_a_pass() {
        let nothing = |_: f64, _: f64| false;
        let shank = |d: f64, h: f64| (d, h) == (4.0, 10.0);
        let wide = |d: f64, _: f64| d == 9.0;
        let run = |src: &str, fails: fn(f64, f64) -> bool| {
            order(
                src,
                &mut NoBolt {
                    inner: FakeBackend::with_common_volume(0.0),
                    fails,
                    under_head: Some(1.0),
                },
            )
        };
        let clear = run(LOCATED, nothing);
        assert_eq!(clear.outcome, OrderOutcome::Ordered, "{}", clear.detail);
        assert_eq!(clear.hardware.len(), 1, "{clear:?}");
        assert_eq!(
            (clear.hardware[0].after, clear.hardware[0].members),
            (2, [0, 1])
        );
        for fails in [shank as fn(f64, f64) -> bool, wide] {
            let report = run(LOCATED, fails);
            assert_eq!(
                report.outcome,
                OrderOutcome::Indeterminate,
                "{}",
                report.detail
            );
            assert!(
                report.detail.contains("`ISO 4762 M4x10`"),
                "{}",
                report.detail
            );
            assert!(report.hardware.is_empty(), "{report:?}");
        }
        // Without a position the bolt is judged by its tool room and its head alone.
        let tool = |d: f64, _: f64| d == 15.0;
        let clear = run(BOLTED, nothing);
        assert_eq!(clear.outcome, OrderOutcome::Ordered, "{}", clear.detail);
        assert_eq!(clear.hardware.len(), 2, "{clear:?}");
        let report = run(BOLTED, tool);
        assert_eq!(
            report.outcome,
            OrderOutcome::Indeterminate,
            "{}",
            report.detail
        );
        assert_eq!(report.stuck_hardware.len(), 2, "{report:?}");
    }

    // Value: protects=a bolt whose seat the kernel fails to measure is INDETERMINATE and named; one
    // with nothing under its head (a hole wider than it) still sits on the outermost face;
    // fails_when=the failure is taken for "nothing there" and the bolt judged where it does not sit
    // (ORDERED); why_new=it was; seam=a backend without that volume; no_claim=a real kernel's
    // failures.
    #[test]
    fn a_seat_the_kernel_cannot_measure_is_no_seat_on_top() {
        let run = |under_head| {
            let mut backend = NoBolt {
                inner: FakeBackend::with_common_volume(0.0),
                fails: |_, _| false,
                under_head,
            };
            order(LOCATED, &mut backend)
        };
        for there in [0.0, 1.0] {
            let report = run(Some(there));
            assert_eq!(report.outcome, OrderOutcome::Ordered, "{}", report.detail);
            assert_eq!(report.hardware.len(), 1, "{report:?}");
        }
        for unknown in [None, Some(f64::NAN)] {
            let report = run(unknown);
            assert_eq!(
                report.outcome,
                OrderOutcome::Indeterminate,
                "{}",
                report.detail
            );
            assert!(
                report.detail.contains("`ISO 4762 M4x10`"),
                "{}",
                report.detail
            );
        }
    }

    // ---- a simple stack has a valid order ---------------------------------

    #[test]
    fn a_simple_stack_has_a_valid_insertion_order() {
        // Nothing collides along any insertion (every sample overlap 0): a full
        // collision-free order exists, ground first.
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = order(BOLTED, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Ordered, "{}", report.detail);
        assert!(report.is_ordered());
        assert!(report.blocked.is_empty());
        // The order covers both members, ground (0) first.
        assert_eq!(report.order, vec![0, 1]);
    }

    /// Two plates joined by a `bayonet` — the placed part carries a real Rz(30deg)
    /// lock twist. Exercises the soundness guard: a rotated solved placement cannot
    /// be cleared by a single straight `+Z` drop, so the order is `Indeterminate`.
    const BAYONET: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() { emit joined(); }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(40.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn joined() -> Solid {
            let a = plate();
            let b = plate();
            bayonet(a.inner, b.inner, 30deg);
            return union(a, b);
        }
    "#;

    #[test]
    fn a_bayonet_twist_makes_the_insertion_order_indeterminate() {
        // EXPECTED: a bayonet seats the part with a non-identity Rz(lock_angle) twist,
        // which the `+Z`-only insertion model cannot express — the soundness guard
        // degrades the whole order to `Indeterminate` (never a silent "assemblable").
        // The compound insert+twist path is the robot_plan module's job, not this
        // insertion-order solver's. (Do NOT weaken the guard to "fix" this.)
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = order(BAYONET, &mut b);
        assert_eq!(
            report.outcome,
            OrderOutcome::Indeterminate,
            "a bayonet's lock twist must degrade the +Z order to Indeterminate: {}",
            report.detail
        );
        assert!(report.is_indeterminate());
    }

    #[test]
    fn a_three_plate_stack_orders_ground_first_then_each_plate() {
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = order(STACK_3, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Ordered, "{}", report.detail);
        assert_eq!(report.order, vec![0, 1, 2], "ground, then b, then c");
        assert!(report.blocked.is_empty());
    }

    #[test]
    fn the_found_order_is_connector_consistent() {
        // The found order must never list a part before the part it mates onto: every
        // non-ground, non-isolated member appears in the order AFTER at least one of
        // its graph neighbours (the BFS-from-ground discipline). Verified on the
        // three-plate stack, where `c` mates onto `b` which mates onto `a` (ground):
        // a connector-inconsistent order (e.g. `c` before `b`) is rejected.
        let d = design_of(STACK_3);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = solve_order(&d, &g, &s, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Ordered, "{}", report.detail);
        // Build each member's placement index in the order.
        let mut placed_at = vec![usize::MAX; g.parts.len()];
        for (i, &m) in report.order.iter().enumerate() {
            placed_at[m] = i;
        }
        for &m in &report.order {
            if m == 0 {
                continue; // the ground needs no predecessor
            }
            // The member's graph neighbours.
            let neighbors: Vec<usize> = g
                .edges
                .iter()
                .filter_map(|e| {
                    if e.a == m {
                        Some(e.b)
                    } else if e.b == m {
                        Some(e.a)
                    } else {
                        None
                    }
                })
                .collect();
            if neighbors.is_empty() {
                continue; // an isolated part has no mate to wait for
            }
            assert!(
                neighbors.iter().any(|&nb| placed_at[nb] < placed_at[m]),
                "member #{m} is placed before any of its mates {neighbors:?} (order {:?})",
                report.order
            );
        }
    }

    #[test]
    fn a_gear_pair_has_a_valid_order() {
        // The two gears sit side by side (+X center distance); a straight +Z
        // insertion of the second never crosses the first => an order exists.
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = order(GEAR_PAIR, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Ordered, "{}", report.detail);
        assert_eq!(report.order, vec![0, 1]);
    }

    // ---- coaxial press-fit: seat excused, approach still checked ----------

    #[test]
    fn a_press_fit_pin_orders_when_only_the_seat_overlaps() {
        // A properly fitting shaft overlaps its bore ONLY once seated (the intended
        // shaft-in-bore overlap). A coaxial mate excuses that seat overlap, and the
        // retracted approach is clear, so an order exists (ground seat, then pin).
        let mut b = SeatOnlyBackend::new(500.0);
        let report = order(PRESSED, &mut b);
        assert_eq!(
            report.outcome,
            OrderOutcome::Ordered,
            "a fitting press-fit pin is insertable (seat overlap excused): {}",
            report.detail
        );
        assert_eq!(report.order, vec![0, 1], "the seat (ground), then the pin");
    }

    #[test]
    fn a_coaxial_pin_too_wide_for_its_bore_is_blocked_on_the_approach() {
        // The narrowed coaxial-seat exclusion (Review 2 HIGH): a pin whose envelope
        // fouls its bore mate on the way IN (overlap at the RETRACTED samples, not just
        // the seat) must be BLOCKED — the blanket exclusion would have waved it through
        // as Ordered. `DepthBackend(clear_above=10)` reads the pin clear while high but
        // overlapping once it descends below 10mm; those near-seat samples are
        // RETRACTED (offset > 0), so they are still tested and confidently block it.
        let mut b = DepthBackend::new(10.0, 500.0);
        let report = order(PRESSED, &mut b);
        assert_eq!(
            report.outcome,
            OrderOutcome::Blocked,
            "a pin too wide to enter its bore must be blocked on the approach, not waved \
             through by the coaxial-seat exclusion: {}",
            report.detail
        );
        assert_eq!(
            report.blocked,
            vec![1],
            "the over-wide pin (member #1) is blocked"
        );
    }

    // ---- a blocked insertion is reported ----------------------------------

    #[test]
    fn a_part_that_collides_along_every_insertion_has_no_order() {
        // Every sample of every candidate collides with a placed part (a large
        // scripted overlap at all depths): after the ground, NO part can be inserted
        // => NO-ORDER, naming the blocked parts. This is the interlocked / blocked
        // case (no straight-line insertion clears the placed set).
        let mut b = FakeBackend::with_common_volume(500.0);
        let report = order(BOLTED, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Blocked, "{}", report.detail);
        assert!(report.has_no_order());
        // The ground (0) is still placed; member 1 is blocked.
        assert_eq!(report.order, vec![0]);
        assert_eq!(report.blocked, vec![1]);
        assert!(report.detail.contains("#1"));
    }

    #[test]
    fn a_near_seat_collision_blocks_the_straight_insertion() {
        // The candidate (plate `b`, seated at +6mm) is CLEAR while retracted high but
        // COLLIDES once it descends near the seat (a real interference a straight-down
        // insertion cannot avoid). The greedy search confirms there is NO order:
        // member 1 is blocked. `clear_above` (10mm) is between the retracted start
        // (~tens of mm) and the seat (+6mm), so early samples are clear and the late
        // (near-seat) samples collide.
        let mut b = DepthBackend::new(10.0, 500.0);
        let report = order(BOLTED, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Blocked, "{}", report.detail);
        assert_eq!(report.blocked, vec![1]);
    }

    #[test]
    fn a_clear_approach_with_a_seated_overlap_below_allowance_still_orders() {
        // A part whose ONLY near-seat overlap is BELOW the press-fit allowance (a
        // tangent touch / boolean fuzz, not a real collision) is still insertable:
        // the seated sample reads clear, so an order exists.
        let mut b = DepthBackend::new(10.0, PRESS_FIT_ALLOWANCE - 0.5);
        let report = order(BOLTED, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Ordered, "{}", report.detail);
        assert_eq!(report.order, vec![0, 1]);
    }

    // ---- the +Z-axis soundness guard --------------------------------------

    #[test]
    fn a_rotated_solved_placement_is_indeterminate_not_a_silent_order() {
        // The single straight +Z insertion axis is only sound for pure-translation
        // placements. If a (future) solver ever placed a member with a ROTATION, a
        // part needing a rotated/lateral approach could not be cleared by a +Z drop —
        // so the search must degrade to Indeterminate (a soft fail), never silently
        // report Ordered. We inject a rotated placement to exercise the guard.
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let mut s = solve(&d, &g);
        // Rotate member 1 by 90° about Z (a non-identity rotation the +Z model cannot
        // reason about), keeping it finite.
        if let Some(slot) = s.placements.get_mut(1) {
            *slot = Some(crate::assembly::Transform {
                rot: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
                trans: [0.0, 0.0, 6.0],
            });
        }
        // Even with an all-clear backend, the rotated placement forces Indeterminate.
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = solve_order(&d, &g, &s, &mut b);
        assert_eq!(
            report.outcome,
            OrderOutcome::Indeterminate,
            "a rotated placement must not be silently reported as ordered: {}",
            report.detail
        );
        assert!(!report.is_ordered());
    }

    // ---- the lattice: no false "assemblable" without a kernel -------------

    #[test]
    fn stub_backend_makes_the_order_indeterminate_not_a_silent_assemblable() {
        // No kernel => common_volume errors. The ground is placed (it needs no
        // insertion), but no SECOND part can be confidently cleared against it, so the
        // result is Indeterminate — never a silent "assemblable". datum-core proves
        // the logic with NO OCCT.
        let mut b = StubBackend::new();
        let report = order(BOLTED, &mut b);
        assert_eq!(
            report.outcome,
            OrderOutcome::Indeterminate,
            "without a kernel an order cannot be confirmed: {}",
            report.detail
        );
        assert!(report.is_indeterminate());
        assert!(
            !report.has_no_order(),
            "indeterminate is a soft, not hard, fail"
        );
        // The ground is still placed; the un-confirmable part is reported blocked.
        assert_eq!(report.order, vec![0]);
        assert_eq!(report.blocked, vec![1]);
    }

    #[test]
    fn a_single_part_design_is_trivially_ordered_even_without_a_kernel() {
        // One solid, no second part to clear against: the lone part is the ground and
        // an order trivially exists — even on the dependency-free stub, because
        // emptiness of the scan IS the proof, not an un-measured guess.
        let src = r#"
            fn main() { emit lone(); }
            fn lone() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(20.0mm, 10.0mm, axis);
            }
        "#;
        let mut b = StubBackend::new();
        let report = order(src, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Ordered, "{}", report.detail);
        assert_eq!(report.order, vec![0]);
        assert!(report.blocked.is_empty());
    }

    #[test]
    fn near_allowance_overlap_is_indeterminate_not_a_confident_order() {
        // A sample overlap exactly at the allowance is within the determinism band:
        // the second part cannot be confidently cleared => Indeterminate, never a
        // confident order or a confident block.
        let mut b = FakeBackend::with_common_volume(PRESS_FIT_ALLOWANCE);
        let report = order(BOLTED, &mut b);
        assert_eq!(
            report.outcome,
            OrderOutcome::Indeterminate,
            "{}",
            report.detail
        );
    }

    // ---- determinism -------------------------------------------------------

    #[test]
    fn the_order_search_is_deterministic() {
        let d = design_of(STACK_3);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut b1 = FakeBackend::with_common_volume(0.0);
        let mut b2 = FakeBackend::with_common_volume(0.0);
        let r1 = solve_order(&d, &g, &s, &mut b1);
        let r2 = solve_order(&d, &g, &s, &mut b2);
        assert_eq!(r1, r2, "the insertion order is reproducible");
    }

    #[test]
    fn a_defensively_empty_graph_is_trivially_ordered() {
        // The `n == 0` guard: a graph with no parts has nothing to order and returns
        // an empty Ordered result (this cannot arise from source — every design has at
        // least the root member — but the guard must not panic / loop).
        let d = design_of(BOLTED);
        let empty = crate::assembly::AssemblyGraph::default();
        let s = crate::assembly::SolveResult::default();
        let mut b = StubBackend::new();
        let report = solve_order(&d, &empty, &s, &mut b);
        assert_eq!(report.outcome, OrderOutcome::Ordered);
        assert!(report.order.is_empty());
        assert!(report.blocked.is_empty());
    }

    // ---- a sanity check on the sampling sweep -----------------------------

    #[test]
    fn sample_offsets_sweep_from_retraction_down_to_the_seat() {
        let retraction = 50.0;
        let samples = sample_count(retraction);
        let first = sample_offset(retraction, samples, 0);
        let last = sample_offset(retraction, samples, samples - 1);
        assert!(
            (first - retraction).abs() < 1e-9,
            "first sample is the retracted start"
        );
        assert!((last - 0.0).abs() < 1e-9, "last sample is the seat");
        // Monotonically decreasing.
        let mut prev = f64::INFINITY;
        for s in 0..samples {
            let o = sample_offset(retraction, samples, s);
            assert!(o <= prev, "samples descend monotonically");
            prev = o;
        }
    }

    #[test]
    fn sample_count_bounds_the_inter_sample_step() {
        // A short sweep keeps the floor count.
        assert_eq!(sample_count(5.0), INSERTION_SAMPLES);
        // A long sweep raises the count so the step stays <= MAX_SAMPLE_STEP_MM.
        let travel = 100.0;
        let n = sample_count(travel);
        assert!(n > INSERTION_SAMPLES, "a long sweep needs more samples");
        let step = travel / (n - 1) as f64;
        assert!(
            step <= MAX_SAMPLE_STEP_MM + 1e-9,
            "inter-sample step {step} must be bounded by {MAX_SAMPLE_STEP_MM}"
        );
        // A pathological extent is capped, never unbounded.
        assert!(sample_count(1.0e12) <= MAX_SAMPLES);
        // A non-finite / non-positive travel falls back to the floor.
        assert_eq!(sample_count(f64::NAN), INSERTION_SAMPLES);
        assert_eq!(sample_count(0.0), INSERTION_SAMPLES);
    }

    #[test]
    fn a_collision_band_narrower_than_the_coarse_step_is_still_caught() {
        // A non-prismatic obstruction the candidate crosses for only PART of its
        // travel — a +Z band [lo, hi] — is the blind spot Review 2 flagged: an
        // 8-sample sweep over this stack's travel has a ~5mm step that could step
        // OVER the band, but the bounded-step (<=2mm) sweep must land a sample inside
        // it. The band here is ~3mm wide: wider than the bounded step (so a sample is
        // guaranteed to fall in it) but narrower than the coarse 8-sample step.
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        // Every BOLTED member is an on-axis primitive (shape_height is exact), so the
        // measured-extent fallback is never exercised and the offset is numerically the
        // same as before the imported-part fix; lower once to supply the placements/backend.
        let mut b0 = FakeBackend::with_common_volume(0.0);
        let (_root, placements) =
            crate::geom::lower_with_placements(&d, &mut b0).expect("BOLTED lowers on the stub");
        let retraction = retraction_offset(&d, &g, &s, &placements, &mut b0)
            .expect("every BOLTED member has an exact IR height");
        // The coarse (fixed 8-sample) step exceeds the band width; the bounded step
        // does not — so this band exercises exactly the closed blind spot.
        let coarse_step = retraction / (INSERTION_SAMPLES - 1) as f64;
        let mid = retraction / 2.0;
        let band_lo = mid - 1.5;
        let band_hi = mid + 1.5;
        assert!(
            coarse_step > (band_hi - band_lo),
            "the band must be narrower than the coarse step to be a real blind spot"
        );
        let mut b = BandBackend::new(band_lo, band_hi, 500.0);
        let report = order(BOLTED, &mut b);
        // The bounded-step sweep lands a sample inside the band => member 1 is
        // confidently blocked (not a false Ordered).
        assert_eq!(
            report.outcome,
            OrderOutcome::Blocked,
            "the finer sweep must catch the in-band collision: {}",
            report.detail
        );
        assert_eq!(report.blocked, vec![1]);
    }

    // ---- align_z_to: shortest-arc rotation of +Z onto a target axis -------

    /// Apply a Rodrigues rotation of `angle` about the unit axis `(ax, ay, az)` to the
    /// vector `v` — the SAME rotation `backend.rotate` realizes — so a test can verify
    /// the rotation `align_z_to` returns actually carries +Z near the target, without a
    /// kernel. Assumes the axis is unit length (as `align_z_to` returns).
    fn rotate_vec(axis: (f64, f64, f64), angle: f64, v: [f64; 3]) -> [f64; 3] {
        let (kx, ky, kz) = axis;
        let (c, s) = (angle.cos(), angle.sin());
        // k × v
        let cross = [
            ky * v[2] - kz * v[1],
            kz * v[0] - kx * v[2],
            kx * v[1] - ky * v[0],
        ];
        // k · v
        let dot = kx * v[0] + ky * v[1] + kz * v[2];
        // v cos + (k×v) sin + k (k·v)(1-cos)
        [
            v[0] * c + cross[0] * s + kx * dot * (1.0 - c),
            v[1] * c + cross[1] * s + ky * dot * (1.0 - c),
            v[2] * c + cross[2] * s + kz * dot * (1.0 - c),
        ]
    }

    fn approx(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
        (a[0] - b[0]).abs() < tol && (a[1] - b[1]).abs() < tol && (a[2] - b[2]).abs() < tol
    }

    #[test]
    fn align_z_to_plus_z_is_the_identity() {
        // The target is +Z itself: no rotation needed. A canonical identity (axis +Z,
        // angle 0) keeps the degenerate-parallel case deterministic.
        let (ax, ay, az, angle) = align_z_to([0.0, 0.0, 1.0]);
        assert_eq!((ax, ay, az, angle), (0.0, 0.0, 1.0, 0.0));
    }

    #[test]
    fn align_z_to_plus_x_is_ninety_degrees_about_plus_y() {
        // Carrying +Z onto +X is a +90° rotation about +Y: cross(+Z,+X) = (0,1,0).
        let (ax, ay, az, angle) = align_z_to([1.0, 0.0, 0.0]);
        assert!(approx([ax, ay, az], [0.0, 1.0, 0.0], 1e-12), "axis is +Y");
        assert!(
            (angle - std::f64::consts::FRAC_PI_2).abs() < 1e-12,
            "angle is 90°, got {angle}"
        );
        // And applying it maps +Z onto +X.
        let mapped = rotate_vec((ax, ay, az), angle, [0.0, 0.0, 1.0]);
        assert!(
            approx(mapped, [1.0, 0.0, 0.0], 1e-9),
            "+Z maps to +X, got {mapped:?}"
        );
    }

    #[test]
    fn align_z_to_minus_z_is_a_pi_rotation_about_canonical_plus_x() {
        // The antiparallel target −Z has no well-defined shortest-arc axis (the cross
        // product is zero), so the canonical +X is chosen and the angle is π.
        let (ax, ay, az, angle) = align_z_to([0.0, 0.0, -1.0]);
        assert_eq!((ax, ay, az), (1.0, 0.0, 0.0), "canonical +X axis");
        assert!(
            (angle - std::f64::consts::PI).abs() < 1e-12,
            "angle is π, got {angle}"
        );
        // Applying it maps +Z onto −Z.
        let mapped = rotate_vec((ax, ay, az), angle, [0.0, 0.0, 1.0]);
        assert!(
            approx(mapped, [0.0, 0.0, -1.0], 1e-9),
            "+Z maps to −Z, got {mapped:?}"
        );
    }

    #[test]
    fn align_z_to_off_axis_targets_map_plus_z_onto_them() {
        // A couple of arbitrary off-axis unit targets: the returned rotation must carry
        // +Z onto each (verifying the axis/angle math directly, no kernel).
        let targets = [
            normalize([1.0, 1.0, 1.0]),
            normalize([0.0, 3.0, 4.0]),
            normalize([-2.0, 1.0, 2.0]),
            normalize([0.5, -0.5, -0.8]),
        ];
        for t in targets {
            let (ax, ay, az, angle) = align_z_to(t);
            // The returned axis is unit length (a clean rotation axis).
            let alen = (ax * ax + ay * ay + az * az).sqrt();
            assert!(
                (alen - 1.0).abs() < 1e-9,
                "axis must be unit, got len {alen}"
            );
            let mapped = rotate_vec((ax, ay, az), angle, [0.0, 0.0, 1.0]);
            assert!(
                approx(mapped, t, 1e-9),
                "+Z must map onto {t:?}, got {mapped:?}"
            );
        }
    }

    fn normalize(v: [f64; 3]) -> [f64; 3] {
        let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        [v[0] / len, v[1] / len, v[2] / len]
    }

    #[test]
    fn align_z_to_is_deterministic() {
        // Same input twice is BIT-identical (pure arithmetic, no HashMap, no I/O).
        let t = normalize([0.3, -0.7, 0.5]);
        let a = align_z_to(t);
        let b = align_z_to(t);
        assert_eq!(a, b, "align_z_to must be bit-identical for the same input");
    }

    // ---- straight_path_is_clear: the assembly-graph-free path primitive ---

    #[test]
    fn straight_path_is_clear_with_no_statics_is_trivially_clear() {
        // Nothing to foul: the sweep is trivially clear (emptiness of the scan IS the
        // proof). Holds even on the dependency-free stub (no kernel call is made).
        let mut b = StubBackend::new();
        let moving = b.cylinder(8.0, 12.0).expect("stub builds a cylinder");
        let status = straight_path_is_clear(&mut b, moving, &[], [0.0, 0.0, 1.0], 25.0);
        assert_eq!(status, Status::Pass, "no statics ⇒ trivially clear");
    }

    #[test]
    fn straight_path_is_clear_is_indeterminate_on_the_stub_with_statics() {
        // With a static to measure against but NO kernel, common_volume errors at every
        // sample, so no sample can be confidently cleared ⇒ Indeterminate, NEVER a
        // silent Pass. (The real pass/fail behaviour is covered by an occt-backed test.)
        //
        // TODO(M2): add an occt-backed straight_path_is_clear test — a real moving solid
        // swept past a real static — asserting a confident Pass for a clear channel and
        // a confident Fail for a fouling one, once M2 lands the insertion-channel fixture.
        let mut b = StubBackend::new();
        let moving = b.cylinder(8.0, 12.0).expect("stub builds a cylinder");
        let static_a = b.cylinder(20.0, 6.0).expect("stub builds a cylinder");
        let status = straight_path_is_clear(&mut b, moving, &[static_a], [0.0, 0.0, 1.0], 25.0);
        assert_eq!(
            status,
            Status::Indeterminate,
            "no kernel ⇒ unmeasured ⇒ Indeterminate, never a silent Pass"
        );
    }

    // ---- M2 conservative straight-separation: measured-step-bounded sweep -----

    #[test]
    fn conservative_sample_count_bounds_the_step_by_the_measured_safe_step() {
        // A usable safe step yields a count whose realized inter-sample step is <= it, and
        // is never coarser than the base floor.
        let travel = 50.0;
        let safe_step = 0.5;
        let n = conservative_sample_count(travel, safe_step).expect("a positive step is usable");
        assert!(n >= INSERTION_SAMPLES, "never coarser than the base floor");
        let realized = travel / (n - 1) as f64;
        assert!(
            realized <= safe_step + 1e-9,
            "realized step {realized} must be bounded by the measured safe step {safe_step}"
        );
    }

    #[test]
    fn conservative_sample_count_refuses_an_unestablishable_or_uncapped_step() {
        // A non-finite / non-positive step is not establishable ⇒ None (⇒ Indeterminate).
        assert_eq!(conservative_sample_count(50.0, f64::NAN), None);
        assert_eq!(conservative_sample_count(50.0, 0.0), None);
        assert_eq!(conservative_sample_count(50.0, -1.0), None);
        // A step so fine it would need MORE than the hard cap of samples cannot be honored
        // within the bounded/fuel-limited budget ⇒ None, NEVER a coarser silent count.
        assert_eq!(
            conservative_sample_count(1.0e9, 1.0e-6),
            None,
            "a step that blows the sample cap must be Indeterminate, not clamped down coarse"
        );
        // No travel to sweep: the base count is trivially safe.
        assert_eq!(conservative_sample_count(0.0, 1.0), Some(INSERTION_SAMPLES));
    }

    #[test]
    fn conservative_separation_no_statics_is_clear_and_stub_with_statics_is_indeterminate() {
        // Nothing to foul ⇒ trivially clear (emptiness of the scan is the proof).
        let mut b = StubBackend::new();
        let moving = b.cylinder(8.0, 12.0).expect("stub builds a cylinder");
        assert_eq!(
            conservative_separation_status(&mut b, moving, &[], [0.0, 0.0, 1.0], 25.0, 0.5),
            Status::Pass,
        );
        // A static to measure against but NO kernel ⇒ unmeasured ⇒ Indeterminate, never a
        // silent Pass.
        let stat = b.cylinder(20.0, 6.0).expect("stub builds a cylinder");
        assert_eq!(
            conservative_separation_status(&mut b, moving, &[stat], [0.0, 0.0, 1.0], 25.0, 0.5),
            Status::Indeterminate,
        );
    }

    #[test]
    fn conservative_separation_is_indeterminate_when_no_safe_step_can_be_established() {
        // Even with an all-clear kernel, an un-establishable safe step (here a step that
        // would blow the sample cap) is Indeterminate — never a coarse silent Pass that
        // could tunnel a thin trap. This is the codex soundness bar made concrete.
        let mut b = FakeBackend::with_common_volume(0.0);
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        let status =
            conservative_separation_status(&mut b, moving, &[stat], [0.0, 0.0, 1.0], 1.0e9, 1.0e-6);
        assert_eq!(
            status,
            Status::Indeterminate,
            "an un-honorable safe step must be Indeterminate, not a coarse Pass"
        );
    }

    #[test]
    fn conservative_separation_catches_a_thin_trap_that_a_coarse_step_tunnels() {
        // THE soundness upgrade: a thin trapping feature — a +Z band [24.5, 25.5] (1 mm,
        // modeling a lug/flange the part crosses for only part of its travel) — that a
        // COARSE fixed step steps OVER (a false clear) must be CAUGHT by the measured-step
        // sweep. Same geometry, same retraction; only the sampling density differs.
        let retraction = 50.0;
        let band_lo = 24.5;
        let band_hi = 25.5;

        // A coarse 3 mm step lands NO sample inside the 1 mm band ⇒ a false clear (the
        // tunnel the flat sweep suffers). This documents WHY the conservative step matters.
        let mut coarse = BandBackend::new(band_lo, band_hi, 500.0);
        let moving_c = coarse.cylinder(8.0, 12.0).expect("cylinder");
        let stat_c = coarse.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_separation_status(
                &mut coarse,
                moving_c,
                &[stat_c],
                [0.0, 0.0, 1.0],
                retraction,
                3.0,
            ),
            Status::Pass,
            "a coarse step tunnels the thin band (the very failure the M2 bound closes)"
        );

        // A measured safe step derived from the ~1 mm feature (0.25 mm) lands a sample IN
        // the band ⇒ a confident Fail (a real trap), never a false clear.
        let mut fine = BandBackend::new(band_lo, band_hi, 500.0);
        let moving_f = fine.cylinder(8.0, 12.0).expect("cylinder");
        let stat_f = fine.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_separation_status(
                &mut fine,
                moving_f,
                &[stat_f],
                [0.0, 0.0, 1.0],
                retraction,
                0.25,
            ),
            Status::Fail,
            "the measured-step sweep must catch the in-band trap the coarse step tunneled"
        );
    }

    #[test]
    fn motion_clearance_is_strict_where_the_press_fit_path_is_lenient() {
        // FIX 3: a ~0.5 mm³ overlap is a tolerable INTENDED press-fit at a seat, but a real FOUL
        // for a SWEPT motion (a body driving through material). The legacy and inference paths
        // must decide it OPPOSITELY — the motion path must NOT inherit the press-fit tolerance.
        let overlap = 0.5; // above MOTION_CLEARANCE_ALLOWANCE (0.01), below PRESS_FIT_ALLOWANCE (1.0)
        assert!(overlap > MOTION_CLEARANCE_ALLOWANCE && overlap < PRESS_FIT_ALLOWANCE);

        // Legacy insertion-CHANNEL path: 0.5 mm³ is within the press-fit allowance ⇒ still clear.
        let mut legacy = FakeBackend::with_common_volume(overlap);
        let moving = legacy.cylinder(8.0, 12.0).expect("cylinder");
        let stat = legacy.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            straight_path_is_clear(&mut legacy, moving, &[stat], [0.0, 0.0, 1.0], 30.0),
            Status::Pass,
            "the legacy press-fit channel path tolerates a 0.5 mm³ seat overlap"
        );

        // Inference STRAIGHT-PULL path: the SAME 0.5 mm³ is a confident FOUL ⇒ NOT Pass.
        let mut motion = FakeBackend::with_common_volume(overlap);
        let m2 = motion.cylinder(8.0, 12.0).expect("cylinder");
        let s2 = motion.cylinder(20.0, 6.0).expect("cylinder");
        let sep =
            conservative_separation_status(&mut motion, m2, &[s2], [0.0, 0.0, 1.0], 30.0, 0.5);
        assert_ne!(
            sep,
            Status::Pass,
            "the motion path must NOT wave a 0.5 mm³ overlap through"
        );
        assert_eq!(
            sep,
            Status::Fail,
            "a 0.5 mm³ swept overlap is a confident foul on the motion path"
        );

        // Inference intermediate-TWIST path: likewise a confident jam, never a silent clear.
        let mut twist = FakeBackend::with_common_volume(overlap);
        let m3 = twist.cylinder(8.0, 12.0).expect("cylinder");
        let s3 = twist.cylinder(20.0, 6.0).expect("cylinder");
        let tw = conservative_twist_clearance(
            &mut twist,
            m3,
            &[s3],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            0.5,
            0.05,
        );
        assert_ne!(
            tw,
            Status::Pass,
            "the twist path must NOT wave a 0.5 mm³ overlap through"
        );
        assert_eq!(
            tw,
            Status::Fail,
            "a 0.5 mm³ mid-twist overlap is a confident jam"
        );
    }

    // ---- M3 rotate_about_axis + conservative_twist_clearance --------------------------

    /// A backend whose `common_volume` is scripted BY THE TWIST ANGLE of its first argument: a
    /// rotation whose angle (read off the recorded `StubNode::Rotate` chain) lands inside the
    /// `[band_lo, band_hi]` radian band reads as a JAM (`jam_volume`), every other angle as clear
    /// (overlap 0). This lets a test place a narrow angular obstruction — a detent — WITHOUT a
    /// kernel, the angular analogue of `BandBackend`. Rotation about `+Z` through the origin is a
    /// single `rotate()` op, so the angle is the outermost `Rotate` node's angle.
    struct AngleBandBackend {
        inner: StubBackend,
        band_lo: f64,
        band_hi: f64,
        jam_volume: f64,
    }
    impl AngleBandBackend {
        fn new(band_lo: f64, band_hi: f64, jam_volume: f64) -> Self {
            AngleBandBackend {
                inner: StubBackend::new(),
                band_lo,
                band_hi,
                jam_volume,
            }
        }
        /// The twist angle a handle carries, from the outermost recorded `Rotate` node (the M3
        /// twist rotates the mounted body once about the axis, so the outermost op is the twist).
        fn angle_of(&self, mut h: Handle) -> f64 {
            use crate::geom::StubNode;
            let mut guard = 1024;
            while guard > 0 {
                guard -= 1;
                match self.inner.node(h) {
                    Some(StubNode::Rotate { angle, .. }) => return *angle,
                    Some(StubNode::Translate { inner, .. }) => h = *inner,
                    _ => break,
                }
            }
            0.0
        }
    }
    impl GeometryBackend for AngleBandBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            self.inner.rotate(h, ax, ay, az, angle)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, _b: Handle) -> GeometryResult<f64> {
            let angle = self.angle_of(a);
            if angle >= self.band_lo && angle <= self.band_hi {
                Ok(self.jam_volume)
            } else {
                Ok(0.0)
            }
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    #[test]
    fn rotate_about_axis_is_identity_at_zero_and_records_a_rotate_off_the_origin() {
        use crate::geom::StubNode;
        let mut b = StubBackend::new();
        let h = b.cylinder(10.0, 20.0).expect("cylinder");
        // Zero angle is the identity: the same handle back, no op recorded.
        let same = rotate_about_axis(&mut b, h, [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.0).expect("id");
        assert_eq!(same, h, "a zero twist returns the handle unchanged");
        // About +Z through the origin: a single rotate, no wrapping translates.
        let r = rotate_about_axis(&mut b, h, [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.5).expect("rot");
        assert!(
            matches!(b.node(r), Some(StubNode::Rotate { inner, angle, .. }) if *inner == h && (*angle - 0.5).abs() < 1e-12),
            "on-axis twist is one Rotate of the handle"
        );
        // About a +Z line offset in X: translate(-loc) → rotate → translate(+loc).
        let off = rotate_about_axis(&mut b, h, [0.0, 0.0, 1.0], [5.0, 0.0, 0.0], 0.5).expect("rot");
        assert!(
            matches!(b.node(off), Some(StubNode::Translate { dx, .. }) if (*dx - 5.0).abs() < 1e-12),
            "an off-origin axis shifts back by +loc after rotating"
        );
    }

    #[test]
    fn twist_clearance_passes_when_clear_and_fails_on_a_confident_jam() {
        // Every rotation clear (overlap 0) ⇒ the whole twist is clear.
        let mut clear = FakeBackend::with_common_volume(0.0);
        let moving = clear.cylinder(8.0, 12.0).expect("cylinder");
        let stat = clear.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(
                &mut clear,
                moving,
                &[stat],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 0.0],
                0.5,
                0.05
            ),
            Status::Pass,
            "an all-clear rotation is Pass"
        );
        // A confident overlap at every angle ⇒ the twist jams.
        let mut jam = FakeBackend::with_common_volume(500.0);
        let moving = jam.cylinder(8.0, 12.0).expect("cylinder");
        let stat = jam.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(
                &mut jam,
                moving,
                &[stat],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 0.0],
                0.5,
                0.05
            ),
            Status::Fail,
            "a confidently interpenetrating rotation is Fail (a jam)"
        );
    }

    #[test]
    fn twist_clearance_conservative_step_catches_a_narrow_detent_a_coarse_step_tunnels() {
        // THE angular soundness upgrade (codex hole #1): a narrow angular detent — a jam over
        // [0.33, 0.37] rad (~2.3° wide, sitting BETWEEN the coarse samples at 0.3 and 0.4)
        // partway through a 1.0 rad twist — that a COARSE angular step steps OVER (a false clear)
        // must be CAUGHT by the conservative (measured) step.
        let band_lo = 0.33;
        let band_hi = 0.37;
        let total = 1.0;

        // A coarse 0.1 rad step lands NO sample inside the ~0.04 rad band ⇒ a false clear.
        let mut coarse = AngleBandBackend::new(band_lo, band_hi, 500.0);
        let moving = coarse.cylinder(8.0, 12.0).expect("cylinder");
        let stat = coarse.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(
                &mut coarse,
                moving,
                &[stat],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 0.0],
                total,
                0.1
            ),
            Status::Pass,
            "a coarse angular step tunnels the narrow detent (the failure the M3 bound closes)"
        );

        // A fine 0.01 rad step (a small safe-step over a large radius) lands a sample IN the band
        // ⇒ a confident Fail — the mid-twist jam is caught, never a false clear.
        let mut fine = AngleBandBackend::new(band_lo, band_hi, 500.0);
        let moving = fine.cylinder(8.0, 12.0).expect("cylinder");
        let stat = fine.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(
                &mut fine,
                moving,
                &[stat],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 0.0],
                total,
                0.01
            ),
            Status::Fail,
            "the conservative angular step must catch the detent the coarse step tunneled"
        );
    }

    #[test]
    fn twist_clearance_is_indeterminate_without_a_kernel_or_an_unestablishable_step() {
        // No kernel ⇒ common_volume errors ⇒ no rotation can be confidently cleared ⇒
        // Indeterminate, never a silent Pass.
        let mut b = StubBackend::new();
        let moving = b.cylinder(8.0, 12.0).expect("cylinder");
        let stat = b.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(
                &mut b,
                moving,
                &[stat],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 0.0],
                0.5,
                0.05
            ),
            Status::Indeterminate,
            "no kernel ⇒ Indeterminate"
        );
        // An un-establishable angular step (would exceed the hard sample cap) is Indeterminate
        // even with an all-clear kernel — never a coarse silent Pass.
        let mut clear = FakeBackend::with_common_volume(0.0);
        let moving = clear.cylinder(8.0, 12.0).expect("cylinder");
        let stat = clear.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(
                &mut clear,
                moving,
                &[stat],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 0.0],
                1.0e6,
                1.0e-6
            ),
            Status::Indeterminate,
            "an un-honorable angular step is Indeterminate, not a coarse Pass"
        );
    }

    // ---- the pruned search ---------------------------------------------------

    #[test]
    fn the_exhaustive_switch_parses_the_usual_truthy_values() {
        for on in ["1", "true", "TRUE", " on ", "Yes"] {
            assert_eq!(
                OrderSearch::from_env_value(Some(on)),
                OrderSearch::Exhaustive,
                "{on:?}"
            );
        }
        for off in ["0", "false", "off", "", "exhaustive"] {
            assert_eq!(
                OrderSearch::from_env_value(Some(off)),
                OrderSearch::Pruned,
                "{off:?}"
            );
        }
        assert_eq!(OrderSearch::from_env_value(None), OrderSearch::Pruned);
        assert_eq!(OrderSearch::default(), OrderSearch::Pruned);
    }

    /// Run both searches on one design with two fresh, identically-scripted backends.
    fn both_searches<B: GeometryBackend>(
        src: &str,
        mut make: impl FnMut() -> B,
    ) -> (InsertionOrder, InsertionOrder) {
        let d = design_of(src);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let pruned = solve_order_with_search(&d, &g, &s, &mut make(), &[], OrderSearch::Pruned);
        let exhaustive =
            solve_order_with_search(&d, &g, &s, &mut make(), &[], OrderSearch::Exhaustive);
        (pruned, exhaustive)
    }

    #[test]
    fn the_pruned_search_matches_the_exhaustive_reference_on_every_scripted_backend() {
        // The memo and the early termination may never change an order or a verdict:
        // every scripted decision path (clear, blocked, knife-edge, seat-only, a thin
        // collision band, no kernel) gives the SAME report under both searches.
        for src in [BOLTED, STACK_3, GEAR_PAIR, PRESSED] {
            let cases: Vec<(InsertionOrder, InsertionOrder, &str)> = vec![
                {
                    let (p, e) = both_searches(src, || FakeBackend::with_common_volume(0.0));
                    (p, e, "all clear")
                },
                {
                    let (p, e) = both_searches(src, || FakeBackend::with_common_volume(150.0));
                    (p, e, "all colliding")
                },
                {
                    let (p, e) =
                        both_searches(src, || FakeBackend::with_common_volume(PRESS_FIT_ALLOWANCE));
                    (p, e, "knife-edge")
                },
                {
                    let (p, e) = both_searches(src, || DepthBackend::new(3.0, 150.0));
                    (p, e, "near-seat collision")
                },
                {
                    let (p, e) = both_searches(src, || BandBackend::new(10.0, 11.0, 150.0));
                    (p, e, "thin band")
                },
                {
                    let (p, e) = both_searches(src, || SeatOnlyBackend::new(150.0));
                    (p, e, "seat only")
                },
                {
                    let (p, e) = both_searches(src, StubBackend::new);
                    (p, e, "no kernel")
                },
            ];
            for (pruned, exhaustive, what) in cases {
                assert_eq!(pruned, exhaustive, "{what}: the pruned search diverged");
            }
        }
    }

    /// Counts the booleans and translates a sweep runs (no kernel: the scripted
    /// `common_volume` answer for every pair).
    struct CountingBackend {
        inner: StubBackend,
        common_volume: f64,
        booleans: usize,
    }
    impl CountingBackend {
        fn new(v: f64) -> Self {
            CountingBackend {
                inner: StubBackend::new(),
                common_volume: v,
                booleans: 0,
            }
        }
    }
    impl GeometryBackend for CountingBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            self.inner.rotate(h, ax, ay, az, angle)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            self.booleans += 1;
            Ok(self.common_volume)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    fn bx(min: [f64; 3], max: [f64; 3]) -> BBox {
        BBox { min, max }
    }

    #[test]
    fn a_provably_apart_pair_runs_no_boolean_and_an_unknown_box_runs_every_sample() {
        let mut b = CountingBackend::new(150.0);
        let moving = b.cylinder(4.0, 4.0).expect("cylinder");
        let stat = b.cylinder(4.0, 4.0).expect("cylinder");
        let mbox = bx([0.0; 3], [4.0; 3]);
        // A static 10 mm to the side of the +Z sweep: never within the margin.
        let side = bx([14.0, 0.0, 0.0], [18.0, 4.0, 4.0]);
        let r = 100.0;
        let n = sample_count(r);
        let st = sweep_pair(
            &mut b,
            moving,
            Some(&mbox),
            [0.0, 0.0, 1.0],
            r,
            n,
            stat,
            Some(&side),
            false,
            PRESS_FIT_ALLOWANCE,
        );
        assert_eq!(
            (st, b.booleans),
            (Status::Pass, 0),
            "apart => proven clear, no boolean"
        );
        // Unknown boxes: the exact path, every sample booleaned (the reference).
        let mut c = CountingBackend::new(0.0);
        let moving = c.cylinder(4.0, 4.0).expect("cylinder");
        let stat = c.cylinder(4.0, 4.0).expect("cylinder");
        let st = sweep_pair(
            &mut c,
            moving,
            None,
            [0.0, 0.0, 1.0],
            r,
            n,
            stat,
            Some(&side),
            false,
            PRESS_FIT_ALLOWANCE,
        );
        assert_eq!((st, c.booleans), (Status::Pass, n));
    }

    #[test]
    fn the_booleans_per_pair_do_not_grow_with_the_retraction() {
        // A static just above the seated part (inside the sweep): only the samples where
        // the boxes come close reach the kernel — the same count for a 100 mm and a
        // 4 m retraction (both sample grids step 2 mm), not 51 vs 2001.
        let count = |r: f64| {
            let mut b = CountingBackend::new(0.0);
            let moving = b.cylinder(4.0, 4.0).expect("cylinder");
            let stat = b.cylinder(4.0, 4.0).expect("cylinder");
            let mbox = bx([0.0; 3], [4.0; 3]);
            let above = bx([0.0, 0.0, 10.0], [4.0, 4.0, 14.0]);
            let st = sweep_pair(
                &mut b,
                moving,
                Some(&mbox),
                [0.0, 0.0, 1.0],
                r,
                sample_count(r),
                stat,
                Some(&above),
                false,
                PRESS_FIT_ALLOWANCE,
            );
            assert_eq!(st, Status::Pass);
            b.booleans
        };
        let (near, far) = (count(100.0), count(4_000.0));
        assert!(
            near > 0 && near <= 8,
            "{near} booleans for the overlap span"
        );
        assert_eq!(
            near, far,
            "the kernel work is independent of the retraction"
        );
    }

    /// A tiny deterministic generator for the property tests (no `rand` dependency).
    struct Lcg(u64);
    impl Lcg {
        fn unit(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn range(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.unit()
        }
        fn boxed(&mut self, spread: f64) -> BBox {
            let mut min = [0.0; 3];
            let mut max = [0.0; 3];
            for k in 0..3 {
                min[k] = self.range(-spread, spread);
                max[k] = min[k] + self.range(0.01, 30.0);
            }
            bx(min, max)
        }
    }

    #[test]
    fn the_sweep_window_is_a_superset_of_every_not_provably_apart_sample() {
        // Soundness of the analytic window: every sample it leaves out must be one the
        // exact per-sample test calls provably apart — over axis-aligned, oblique and
        // nearly-degenerate axes, short and long retractions.
        let mut g = Lcg(0x5eed);
        let mut checked = 0usize;
        for case in 0..4000 {
            let mbox = g.boxed(40.0);
            let sbox = g.boxed(60.0);
            let axis = match case % 4 {
                0 => [0.0, 0.0, 1.0],
                1 => [-1.0, 0.0, 0.0],
                2 => {
                    let v = [g.range(-1.0, 1.0), g.range(-1.0, 1.0), g.range(-1.0, 1.0)];
                    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-9);
                    [v[0] / l, v[1] / l, v[2] / l]
                }
                _ => {
                    let e = 1e-9 * g.unit();
                    let l = (1.0 + 2.0 * e * e).sqrt();
                    [e / l, 1.0 / l, -e / l]
                }
            };
            let r = if case % 3 == 0 {
                g.range(0.01, 10.0)
            } else {
                g.range(10.0, 600.0)
            };
            let samples = sample_count(r);
            let window = sweep_window(&mbox, &sbox, axis, r, samples);
            for s in 0..samples {
                let inside = window.as_ref().is_some_and(|w| w.contains(&s));
                if !inside {
                    let t = sample_offset(r, samples, s);
                    assert!(
                        box_separation(&shifted_box(&mbox, axis, t), &sbox).is_some(),
                        "case {case}: sample {s} (t = {t}) left out but not provably apart"
                    );
                    checked += 1;
                }
            }
        }
        assert!(
            checked > 10_000,
            "the property must actually exercise skipped samples"
        );
    }

    #[test]
    fn the_rotated_box_encloses_the_turn_in_either_sense_and_the_ball_bounds_it() {
        let mut g = Lcg(0xb0b);
        for _ in 0..500 {
            let b = g.boxed(30.0);
            let v = [g.range(-1.0, 1.0), g.range(-1.0, 1.0), g.range(-1.0, 1.0)];
            let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-6);
            let k = (v[0] / l, v[1] / l, v[2] / l);
            let loc = [
                g.range(-20.0, 20.0),
                g.range(-20.0, 20.0),
                g.range(-20.0, 20.0),
            ];
            let angle = g.range(-3.2, 3.2);
            let rb = rotated_box(&b, [k.0, k.1, k.2], loc, angle).expect("a finite rotated box");
            let reach = crate::joint::reach_from(loc, &b);
            for _ in 0..20 {
                let p = [
                    g.range(b.min[0], b.max[0]),
                    g.range(b.min[1], b.max[1]),
                    g.range(b.min[2], b.max[2]),
                ];
                for sense in [1.0, -1.0] {
                    let q = rotate_vec(
                        k,
                        sense * angle,
                        [p[0] - loc[0], p[1] - loc[1], p[2] - loc[2]],
                    );
                    let q = [q[0] + loc[0], q[1] + loc[1], q[2] + loc[2]];
                    for (i, &qi) in q.iter().enumerate() {
                        assert!(
                            rb.min[i] - 1e-9 <= qi && qi <= rb.max[i] + 1e-9,
                            "outside the rotated box"
                        );
                    }
                    let dist = ((q[0] - loc[0]).powi(2)
                        + (q[1] - loc[1]).powi(2)
                        + (q[2] - loc[2]).powi(2))
                    .sqrt();
                    assert!(dist <= reach + 1e-9, "outside the reach sphere");
                }
            }
        }
        assert!(
            rotated_box(&bx([0.0; 3], [1.0; 3]), [0.0; 3], [0.0; 3], 1.0).is_none(),
            "degenerate axis"
        );
        let unit = bx([0.0; 3], [1.0; 3]);
        assert!(
            ball_apart([5.0, 0.5, 0.5], 3.0, &unit),
            "gap 1 mm > the margin"
        );
        assert!(
            !ball_apart([5.0, 0.5, 0.5], 3.95, &unit),
            "gap inside the margin"
        );
    }

    #[test]
    fn a_pair_verdict_is_memoized_across_passes_and_a_memoized_fail_short_circuits() {
        let mut memo = PairMemo::new(4);
        let mut calls = Vec::new();
        // Pass 1: member 3 against {0, 1, 2}; the pair (3, 1) is Indeterminate.
        let all = [true, true, true, false];
        let st = member_from_pairs(&mut memo, 3, &all, Status::Pass, |o| {
            calls.push(o);
            if o == 1 {
                Status::Indeterminate
            } else {
                Status::Pass
            }
        });
        assert_eq!((st, calls.clone()), (Status::Indeterminate, vec![0, 1, 2]));
        // Pass 2: member 1 removed — no new pair work, and the verdict is the worst of
        // the remaining memoized pairs.
        let fewer = [true, false, true, false];
        let st = member_from_pairs(&mut memo, 3, &fewer, Status::Pass, |o| {
            calls.push(o);
            Status::Fail
        });
        assert_eq!(
            (st, calls.len()),
            (Status::Pass, 3),
            "memoized: no re-sweep"
        );
        // A member-level taint folds in.
        let st = member_from_pairs(&mut memo, 3, &fewer, Status::Indeterminate, |_| {
            Status::Pass
        });
        assert_eq!(st, Status::Indeterminate);
        // A memoized FAIL decides the member before any uncached pair is computed.
        memo.set(2, 3, Status::Fail);
        let st = member_from_pairs(
            &mut memo,
            2,
            &[true, true, false, true],
            Status::Pass,
            |o| {
                calls.push(100 + o);
                Status::Pass
            },
        );
        assert_eq!((st, calls.len()), (Status::Fail, 3));
    }

    /// The stub, with `locate` failing (a kernel that cannot move a solid).
    struct LocateFails(StubBackend);
    impl GeometryBackend for LocateFails {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.0.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.0.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.0.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.0.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.0.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.0.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.0.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.0.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.0.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.0.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.0.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.0.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.0.write_stl(h, p, d)
        }
        fn locate(
            &mut self,
            _h: Handle,
            _axis: [f64; 3],
            _angle: f64,
            _trans: [f64; 3],
        ) -> GeometryResult<Handle> {
            Err(GeometryError::new("scripted: the solid cannot be located"))
        }
    }

    /// A [`LocatedGeom`] over `design` with the given handles and boxes: one straight `+Z`
    /// candidate per member, no joint motions, no screws.
    pub(super) fn bare_geom<'a>(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        handles: Vec<Handle>,
        boxes: Vec<BBox>,
    ) -> LocatedGeom<'a> {
        let n = handles.len();
        LocatedGeom {
            design,
            graph,
            items: Vec::new(),
            aboard: Aboard::default(),
            sboxes: boxes.iter().map(trusted_box).collect(),
            handles,
            boxes,
            cands: vec![
                vec![Candidate {
                    axis: [0.0, 0.0, 1.0],
                    retraction: 30.0,
                    pre: None,
                }];
                n
            ],
            slid: vec![false; n],
            diag_from: vec![1; n],
            both_ways: vec![false; n],
            motions: vec![JointMotion::Straight; n],
            extra: vec![ExtraSnaps::default(); n],
            coax: CoaxialPairs::new(design, graph),
            screw_cuts: Vec::new(),
            sweeps: SweepMemo::default(),
            plans: PlanMemo::default(),
            resolves: ResolveMemo::default(),
            corner_meshes: CornerMeshes::default(),
            pieces: Default::default(),
        }
    }

    // Value: protects=a part that is not simply drawn off (a snap that has to be pressed, a part a
    // lock collar holds) is not put onto a unit on the bench by a straight step; fails_when=its
    // drawn solid is clear on the way and the step is ordered without the press or the lock; why_new=no
    // unit held such a joint; seam=Workbench::way, on boxes; no_claim=ordering such a unit
    #[test]
    fn a_part_with_a_motion_of_its_own_has_no_plain_way_out() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let mut backend = crate::spring_mount::Boxes::default();
        let a = backend.box3(10.0, 10.0, 10.0).expect("a box");
        let b = backend.translate(a, 0.0, 0.0, 11.0).expect("a box");
        let boxes = [a, b].map(|h| backend.measure_bbox(h).expect("its box"));
        let geom = bare_geom(&d, &g, vec![a, b], boxes.to_vec());
        let mut out = |geom: &LocatedGeom| {
            let bench = bench::Workbench::new(geom, 0, &[0, 1], Vec::new());
            let way = bench.way(&mut backend, 1, &bench.present)?;
            Some((geom.cands[1][way].axis, geom.cands[1][way].pre))
        };
        assert_eq!(out(&geom), Some(([0.0, 0.0, 1.0], None)));
        let mut snap = geom.clone();
        snap.motions[1] = JointMotion::Snap {
            partner: 0,
            carved_partner: Some(a),
            carved_self: None,
        };
        assert_eq!(out(&snap), None);
        let mut locked = geom.clone();
        locked.extra[1].locked_by.push(0);
        assert_eq!(out(&locked), None);
    }

    // Value: protects=a maneuver the backend cannot apply never moves a box without its solid; fails_when=apply_move shifts the member's box after a failed locate (the box gate and the kernel then judge different poses) or reports no error; why_new=no test applied a maneuver on a failing backend; seam=none; no_claim=does not drive the search loop to its indeterminate verdict
    #[test]
    fn a_maneuver_the_backend_cannot_apply_is_an_error_and_moves_nothing() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let mut stub = StubBackend::new();
        let a = stub.box3(10.0, 10.0, 10.0).expect("stub box");
        let b = stub.box3(10.0, 10.0, 10.0).expect("stub box");
        let boxes = vec![
            BBox {
                min: [0.0; 3],
                max: [10.0; 3],
            },
            BBox {
                min: [0.0, 0.0, 10.0],
                max: [10.0, 10.0, 20.0],
            },
        ];
        let mv = Maneuver {
            members: vec![1],
            axis: [0.0, 0.0, 1.0],
            distance: 3.0,
            after_removed: 0,
            connector: 0,
        };
        let mut failing = LocateFails(stub);
        let mut geom = bare_geom(&d, &g, vec![a, b], boxes.clone());
        assert!(apply_move(&mut failing, &mut geom, &mv).is_err());
        assert_eq!(geom.handles, vec![a, b], "no solid moved");
        assert_eq!(geom.boxes, boxes, "no box moved");
        assert_eq!(geom.sboxes[1], Some(boxes[1]));
        // A backend that can locate moves the solid and its box together.
        let mut geom = bare_geom(&d, &g, vec![a, b], boxes.clone());
        assert!(apply_move(&mut failing.0, &mut geom, &mv).is_ok());
        assert_ne!(geom.handles[1], b, "the solid moved");
        assert_eq!(geom.boxes[1].min, [0.0, 0.0, 13.0]);
        assert_eq!(geom.boxes[1].max, [10.0, 10.0, 23.0]);
        assert_eq!(geom.boxes[0], boxes[0]);
    }

    // Value: protects=after a maneuver every single-axis member's withdrawal still reaches past the moved cluster; fails_when=apply_move refreshes the extent-based retraction of both-ways members only, so a snap / keyed / `+Z`-drop member keeps the retraction from before the move and its sweep ends short of a cluster raised above the old extent; why_new=no test read a single-axis member's retraction after a move; seam=none; no_claim=does not run the search loop
    #[test]
    fn a_maneuver_refreshes_every_retraction_but_a_lock_collars() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let mut stub = StubBackend::new();
        let h: Vec<Handle> = (0..3)
            .map(|_| stub.box3(10.0, 10.0, 10.0).expect("stub box"))
            .collect();
        let boxes = vec![
            BBox {
                min: [0.0; 3],
                max: [10.0; 3],
            },
            BBox {
                min: [0.0, 0.0, 10.0],
                max: [10.0, 10.0, 20.0],
            },
            BBox {
                min: [20.0, 0.0, 0.0],
                max: [30.0, 10.0, 10.0],
            },
        ];
        // Member #1 raised 50 mm: the assembly now reaches z = 70.
        let mv = Maneuver {
            members: vec![1],
            axis: [0.0, 0.0, 1.0],
            distance: 50.0,
            after_removed: 0,
            connector: 0,
        };
        let mut geom = bare_geom(&d, &g, h.clone(), boxes.clone());
        apply_move(&mut stub, &mut geom, &mv).expect("the stub locates");
        // #2 leaves along +Z on its one parent axis: out past the raised #1.
        assert_eq!(
            geom.cands[2][0].retraction,
            70.0 + RETRACTION_MARGIN_MM,
            "{:?}",
            geom.cands[2]
        );
        // A lock collar keeps its slide travel.
        let mut geom = bare_geom(&d, &g, h, boxes);
        geom.slid[2] = true;
        apply_move(&mut stub, &mut geom, &mv).expect("the stub locates");
        assert_eq!(geom.cands[2][0].retraction, 30.0, "{:?}", geom.cands[2]);
    }

    // Value: protects=a maneuver moves every body the sweeps judge in place of a moved member — the carved snap partner, the extra snaps' carved partners, a member carved for itself, a keyed joint's turn centre; fails_when=apply_move moves handles, boxes and screw cuts only, so later sweeps judge the carved bodies (and turn the keyed member) at the pose before the move; why_new=no test applied a maneuver to a cluster with retained joints; seam=none; no_claim=does not run the search loop or the kernel sweeps
    #[test]
    fn a_maneuver_moves_the_carved_bodies_and_turn_centres_with_their_members() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let mut stub = StubBackend::new();
        let h: Vec<Handle> = (0..7)
            .map(|_| stub.box3(10.0, 10.0, 10.0).expect("stub box"))
            .collect();
        let boxes = vec![
            BBox {
                min: [0.0; 3],
                max: [10.0; 3],
            };
            3
        ];
        let geom_with = |h: &[Handle]| {
            let mut geom = bare_geom(&d, &g, h[..3].to_vec(), boxes.clone());
            // #1 turns on a keyed joint; #2 snaps onto #1 (its carved partner and its own
            // carved body) and passes another snap of #1 (an extra partner); #1 is carved for
            // a joint it receives.
            geom.motions[1] = JointMotion::Keyed {
                axis: [0.0, 0.0, 1.0],
                loc: [5.0, 5.0, 5.0],
                angle: 0.5,
            };
            geom.motions[2] = JointMotion::Snap {
                partner: 1,
                carved_partner: Some(h[3]),
                carved_self: Some(h[4]),
            };
            geom.extra[2].partners = vec![(1, h[5], Some(boxes[1]))];
            geom.extra[1].carved_self = Some(h[6]);
            geom
        };
        let mv = Maneuver {
            members: vec![1],
            axis: [0.0, 0.0, 1.0],
            distance: 50.0,
            after_removed: 0,
            connector: 0,
        };
        let mut geom = geom_with(&h);
        apply_move(&mut stub, &mut geom, &mv).expect("the stub locates");
        let JointMotion::Keyed { loc, .. } = geom.motions[1] else {
            panic!("keyed")
        };
        assert_eq!(loc, [5.0, 5.0, 55.0], "the turn centre moves with #1");
        let told = geom.joint_ways(std::slice::from_ref(&mv));
        let Some(JointWay::Turned { origin, .. }) = told.get(&1) else {
            panic!("{told:?}")
        };
        assert_eq!(
            *origin, [5.0; 3],
            "the order names its place in the solved pose"
        );
        let JointMotion::Snap {
            carved_partner,
            carved_self,
            ..
        } = geom.motions[2]
        else {
            panic!("snap")
        };
        assert!(
            carved_partner.is_some_and(|c| c != h[3]),
            "#1's carved body moves with #1"
        );
        assert_eq!(
            carved_self,
            Some(h[4]),
            "#2 did not move: its own carved body stays"
        );
        let (p, c, bx) = geom.extra[2].partners[0];
        assert!(
            p == 1 && c != h[5],
            "the extra partner's carved body moves with #1"
        );
        assert_eq!(bx.map(|b| (b.min[2], b.max[2])), Some((50.0, 60.0)));
        assert!(
            geom.extra[1].carved_self.is_some_and(|c| c != h[6]),
            "#1 carved for itself moves"
        );
        // A backend that cannot locate moves none of it.
        let mut failing = LocateFails(stub);
        let mut geom = geom_with(&h);
        assert!(apply_move(&mut failing, &mut geom, &mv).is_err());
        let JointMotion::Keyed { loc, .. } = geom.motions[1] else {
            panic!("keyed")
        };
        assert_eq!(loc, [5.0, 5.0, 5.0]);
        assert!(
            matches!(geom.motions[2], JointMotion::Snap { carved_partner: Some(c), .. } if c == h[3])
        );
        assert_eq!(geom.extra[2].partners[0].1, h[5]);
        assert_eq!(geom.extra[1].carved_self, Some(h[6]));
    }

    /// A sleeve on a rod, `slide`d over 0..60 mm and built at 25 mm.
    const SLEEVE: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 80mm, datum_z());
    let sleeve = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let g = provide(rod.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 80mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    slide(g, c, 0mm, 60mm, 25mm);
    let demo = assembly(rod, sleeve);
    emit demo;
}
"#;

    // Value: protects=a carriage's maneuvers stay within its declared range; fails_when=free_moves derives the travel from the solved pose alone, ignoring how far earlier maneuvers moved the cluster, so repeated moves push it past the range end; why_new=no test called free_moves after a maneuver; seam=none; no_claim=does not run the search loop
    #[test]
    fn a_carriage_moved_by_a_maneuver_keeps_only_the_rest_of_its_range() {
        let d = design_of(SLEEVE);
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let present = vec![true; g.parts.len()];
        let clusters = crate::retention::rigid_clusters(&d, &g);
        let up = [0.0, 0.0, 1.0];
        let down = [0.0, 0.0, -1.0];
        let travel = |moves: &[(Vec<usize>, usize, [f64; 3], f64)], dir: [f64; 3]| -> Option<f64> {
            moves
                .iter()
                .find(|(m, _, a, _)| m == &vec![1] && *a == dir)
                .map(|x| x.3)
        };
        // At the build pose (25 mm): 35 mm up, 25 mm down.
        let fresh = free_moves(&d, &g, &s, &present, &clusters, &[]);
        assert!(
            (travel(&fresh, up).expect("up") - 35.0).abs() < 1e-9,
            "{fresh:?}"
        );
        assert!(
            (travel(&fresh, down).expect("down") - 25.0).abs() < 1e-9,
            "{fresh:?}"
        );
        // Raised 30 mm by a maneuver (to 55 mm): 5 mm up, 55 mm down.
        let raised = Maneuver {
            members: vec![1],
            axis: up,
            distance: 30.0,
            after_removed: 0,
            connector: 0,
        };
        let moved = free_moves(
            &d,
            &g,
            &s,
            &present,
            &clusters,
            std::slice::from_ref(&raised),
        );
        assert!(
            (travel(&moved, up).expect("up") - 5.0).abs() < 1e-9,
            "{moved:?}"
        );
        assert!(
            (travel(&moved, down).expect("down") - 55.0).abs() < 1e-9,
            "{moved:?}"
        );
        // Raised to the end of its range: no move further up at all.
        let at_end = Maneuver {
            distance: 5.0,
            ..raised.clone()
        };
        let top = free_moves(&d, &g, &s, &present, &clusters, &[raised, at_end]);
        assert_eq!(travel(&top, up), None, "{top:?}");
        assert!(
            (travel(&top, down).expect("down") - 60.0).abs() < 1e-9,
            "{top:?}"
        );
    }

    /// Axis-aligned boxes judged exactly: each `box3` at the origin, moved by `translate`;
    /// two bodies' common volume is their boxes' overlap, their separation the boxes' gap,
    /// a body's collision mesh its box (none for the `unmeshed` ones: the kernel judges
    /// them). Counts the common-volume booleans.
    pub(super) struct BoxWorld {
        inner: StubBackend,
        boxes: BTreeMap<Handle, BBox>,
        unmeshed: Vec<Handle>,
        booleans: usize,
        /// Whether `intersect` cuts a box down to a box (else it errors, like the default).
        pub(super) clips: bool,
        /// Every handle `collision_mesh` was asked to mesh, in order.
        meshed: Vec<Handle>,
    }

    impl BoxWorld {
        /// A world of `boxes` (`(min, max)` each) and their handles.
        pub(super) fn of(boxes: &[([f64; 3], [f64; 3])]) -> (BoxWorld, Vec<Handle>) {
            let mut w = BoxWorld {
                inner: StubBackend::new(),
                boxes: BTreeMap::new(),
                unmeshed: Vec::new(),
                booleans: 0,
                clips: false,
                meshed: Vec::new(),
            };
            let h = boxes
                .iter()
                .map(|&(lo, hi)| {
                    let b = w
                        .box3(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2])
                        .expect("box");
                    w.translate(b, lo[0], lo[1], lo[2]).expect("placed")
                })
                .collect();
            (w, h)
        }
    }

    /// The outward-wound mesh of an axis-aligned box.
    fn box_mesh(b: &BBox) -> crate::collide::MeshInstance {
        let p = |i: usize| -> [f64; 3] {
            std::array::from_fn(|k| {
                if i & (1 << k) == 0 {
                    b.min[k]
                } else {
                    b.max[k]
                }
            })
        };
        let pos: Vec<[f64; 3]> = (0..8).map(p).collect();
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let tris: Vec<[u32; 3]> = quads
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect();
        crate::collide::MeshInstance {
            mesh: std::sync::Arc::new(
                crate::collide::CollisionMesh::new(&pos, &tris, 0.0).expect("box mesh"),
            ),
            pose: crate::assembly::Transform::IDENTITY,
        }
    }

    impl GeometryBackend for BoxWorld {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            let h = self.inner.box3(dx, dy, dz)?;
            self.boxes.insert(h, bx([0.0; 3], [dx, dy, dz]));
            Ok(h)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            let (true, Some(p), Some(q)) = (
                self.clips,
                self.boxes.get(&a).copied(),
                self.boxes.get(&b).copied(),
            ) else {
                return Err(GeometryError::new("scripted: no clip"));
            };
            let lo: [f64; 3] = std::array::from_fn(|k| p.min[k].max(q.min[k]));
            let hi: [f64; 3] = std::array::from_fn(|k| p.max[k].min(q.max[k]).max(lo[k]));
            let c = self.box3(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2])?;
            self.translate(c, lo[0], lo[1], lo[2])
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            let t = self.inner.translate(h, dx, dy, dz)?;
            if let Some(b) = self.boxes.get(&h).copied() {
                self.boxes.insert(t, shifted_box(&b, [dx, dy, dz], 1.0));
            }
            if self.unmeshed.contains(&h) {
                self.unmeshed.push(t);
            }
            Ok(t)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            let r = self.inner.rotate(h, ax, ay, az, angle)?;
            // With clips on, a quarter turn about the origin (a half-space's frame) keeps a box
            // a box: its rotated corners' box, the rotation right-handed.
            let len = (ax * ax + ay * ay + az * az).sqrt();
            if let (true, Some(b), true) = (self.clips, self.boxes.get(&h).copied(), len > 0.0) {
                let k = [ax / len, ay / len, az / len];
                let (sin, cos) = angle.sin_cos();
                let turn = |v: [f64; 3]| -> [f64; 3] {
                    let kv = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
                    let kxv = [
                        k[1] * v[2] - k[2] * v[1],
                        k[2] * v[0] - k[0] * v[2],
                        k[0] * v[1] - k[1] * v[0],
                    ];
                    std::array::from_fn(|i| v[i] * cos + kxv[i] * sin + k[i] * kv * (1.0 - cos))
                };
                let unit = (0..3).all(|j| {
                    let mut e = [0.0; 3];
                    e[j] = 1.0;
                    turn(e)
                        .iter()
                        .all(|x| x.abs() < 1e-9 || (x.abs() - 1.0).abs() < 1e-9)
                });
                if unit {
                    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
                    for i in 0..8 {
                        let c: [f64; 3] = std::array::from_fn(|q| {
                            if i & (1 << q) == 0 {
                                b.min[q]
                            } else {
                                b.max[q]
                            }
                        });
                        let t = turn(c);
                        for q in 0..3 {
                            lo[q] = lo[q].min(t[q]);
                            hi[q] = hi[q].max(t[q]);
                        }
                    }
                    self.boxes.insert(r, bx(lo, hi));
                }
            }
            Ok(r)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.separation(a, b)
        }
        fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            let (Some(p), Some(q)) = (self.boxes.get(&a), self.boxes.get(&b)) else {
                return Err(GeometryError::new("scripted: not a box"));
            };
            let gap = |k: usize| (p.min[k] - q.max[k]).max(q.min[k] - p.max[k]).max(0.0);
            Ok((0..3).map(|k| gap(k).powi(2)).sum::<f64>().sqrt())
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.booleans += 1;
            let (Some(p), Some(q)) = (self.boxes.get(&a), self.boxes.get(&b)) else {
                return Err(GeometryError::new("scripted: not a box"));
            };
            Ok((0..3)
                .map(|k| (p.max[k].min(q.max[k]) - p.min[k].max(q.min[k])).max(0.0))
                .product())
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            match (self.clips, self.boxes.get(&h)) {
                (true, Some(b)) => Ok((0..3).map(|k| b.max[k] - b.min[k]).product()),
                _ => self.inner.volume(h),
            }
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
            self.boxes
                .get(&h)
                .copied()
                .ok_or_else(|| GeometryError::new("scripted: not a box"))
        }
        fn collision_mesh(&mut self, h: Handle) -> Option<crate::collide::MeshInstance> {
            self.meshed.push(h);
            if self.unmeshed.contains(&h) {
                return None;
            }
            self.boxes.get(&h).map(box_mesh)
        }
        fn arena_mark(&self) -> crate::geom::ArenaMark {
            self.inner.arena_mark()
        }
        fn arena_truncate(&mut self, mark: crate::geom::ArenaMark) -> GeometryResult<()> {
            self.inner.arena_truncate(mark)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    /// [`continuous_slide_status`] of member #1 (moving) against #0 (still) of `world`, the
    /// kernel able to clip boxes when `clips`.
    fn slide_of(
        world: &[([f64; 3], [f64; 3])],
        clips: bool,
        axis: [f64; 3],
        travel: f64,
    ) -> Status {
        let (mut w, h) = BoxWorld::of(world);
        w.clips = clips;
        let (mb, sb) = (w.boxes[&h[1]], w.boxes[&h[0]]);
        continuous_slide_status(
            &mut w,
            h[1],
            &mb,
            h[0],
            &sb,
            axis,
            travel,
            PRESS_FIT_ALLOWANCE,
            false,
        )
    }

    /// A plate (#1) lying on a long ledge (#0), sliding along it in `+X`.
    const LEDGE_WORLD: [([f64; 3], [f64; 3]); 2] = [
        ([-10.0, -10.0, -10.0], [300.0, 30.0, 0.0]),
        ([0.0, 0.0, 0.0], [20.0, 20.0, 5.0]),
    ];

    // Value: protects=a member riding flush on a support is certified by ONE split at the contact's plane (both sides empty of each other), never by the touching poses; fails_when=continuous_slide_status passes a touching pair on its samples, or cannot certify a slide at all; why_new=the split had no unit test; seam=the kernel clip (without it the slide is not certified); no_claim=curved contacts
    #[test]
    fn a_plate_sliding_on_its_ledge_is_certified_through_one_split() {
        assert_eq!(
            slide_of(&LEDGE_WORLD, true, [1.0, 0.0, 0.0], 100.0),
            Status::Pass
        );
        // Without the split (the kernel cannot clip) the touching slide is not certified.
        assert_eq!(
            slide_of(&LEDGE_WORLD, false, [1.0, 0.0, 0.0], 100.0),
            Status::Indeterminate
        );
    }

    // Value: protects=a thin plate passing a thin rib between two samples of the sampled sweep is a collision for the continuous certificate; fails_when=the certificate trusts the samples (or the box gate) between poses; why_new=issue #28 RC6 groups; seam=none; no_claim=the sampled sweep's own soundness (it tunnels here by design)
    #[test]
    fn a_thin_rib_between_samples_fails_the_continuous_certificate() {
        let world = [
            ([-5.0, -5.0, 21.1], [15.0, 15.0, 21.3]),
            ([0.0, 0.0, 0.0], [10.0, 10.0, 0.4]),
        ];
        let (mut w, h) = BoxWorld::of(&world);
        let (mb, sb) = (w.boxes[&h[1]], w.boxes[&h[0]]);
        let samples = sample_count(50.0);
        // The samples (every 2 mm) straddle the overlap (offsets 20.7–21.3 mm).
        assert_eq!(
            sweep_pair(
                &mut w,
                h[1],
                Some(&mb),
                [0.0, 0.0, 1.0],
                50.0,
                samples,
                h[0],
                Some(&sb),
                false,
                PRESS_FIT_ALLOWANCE
            ),
            Status::Pass
        );
        assert_eq!(slide_of(&world, true, [0.0, 0.0, 1.0], 50.0), Status::Fail);
    }

    // Value: protects=a contact split holds only while the motion keeps the plane in place (or leaves it): a motion into it widens the slab past its bound; fails_when=the drift check is dropped or signed the wrong way; why_new=no test; seam=none; no_claim=the exact drift tolerance
    #[test]
    fn a_motion_into_the_contact_plane_is_not_certified() {
        let len = (1.0f64 + 1e-6).sqrt();
        let into = [1.0 / len, 0.0, -1e-3 / len];
        assert_eq!(
            slide_of(&LEDGE_WORLD, true, into, 100.0),
            Status::Indeterminate
        );
        // Leaving the plane narrows the slab: certified.
        let away = [1.0 / len, 0.0, 1e-3 / len];
        assert_eq!(slide_of(&LEDGE_WORLD, true, away, 100.0), Status::Pass);
    }

    // Value: protects=the split tree is bounded: a pair still touching with SLIDE_SPLIT_DEPTH planes split above it is not split again; fails_when=slide_split recurses past the cap; why_new=no test; seam=the caller's plane stack (three planes already split, as four distinct contact planes would leave it — boxes touch in one plane only, so the stack is pre-filled); no_claim=which plane is split first
    #[test]
    fn a_contact_at_the_split_depth_cap_is_indeterminate() {
        let run = |planes: &mut Vec<([f64; 3], f64)>| {
            let (mut w, h) = BoxWorld::of(&LEDGE_WORLD);
            w.clips = true;
            let (mb, sb) = (w.boxes[&h[1]], w.boxes[&h[0]]);
            let mut budget = PRESS_FIT_ALLOWANCE;
            slide_split(
                &mut w,
                (h[1], mb),
                (h[0], sb),
                [1.0, 0.0, 0.0],
                (100.0, PRESS_FIT_ALLOWANCE, false),
                (planes, &mut budget),
            )
        };
        assert_eq!(run(&mut Vec::new()), Status::Pass);
        let mut deep = vec![
            ([1.0, 0.0, 0.0], 50.0),
            ([0.0, 1.0, 0.0], 40.0),
            ([0.0, 0.0, -1.0], 30.0),
        ];
        assert_eq!(deep.len(), SLIDE_SPLIT_DEPTH);
        assert_eq!(run(&mut deep), Status::Indeterminate);
    }

    // Value: protects=a degenerate motion is never certified; fails_when=zero travel or a non-finite / zero axis passes (no pose was measured); why_new=no test; seam=none; no_claim=negative travel (rejected the same way)
    #[test]
    fn a_degenerate_slide_is_indeterminate() {
        let apart = [
            ([100.0, 100.0, 100.0], [110.0, 110.0, 110.0]),
            ([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
        ];
        assert_eq!(
            slide_of(&apart, true, [0.0, 0.0, 1.0], 0.0),
            Status::Indeterminate
        );
        assert_eq!(
            slide_of(&apart, true, [f64::NAN, 0.0, 1.0], 10.0),
            Status::Indeterminate
        );
        assert_eq!(
            slide_of(&apart, true, [0.0, 0.0, 0.0], 10.0),
            Status::Indeterminate
        );
        assert_eq!(slide_of(&apart, true, [0.0, 0.0, 1.0], 10.0), Status::Pass);
    }

    // Value: protects=a member too large for an eighth-of-the-allowance slab at the kernel's tolerance (a 700 mm plate on its ledge) is still split, its thinnest slab charged to the allowance, while a slab that cannot fit the allowance is refused; fails_when=the slab thickness floor rejects every large flush slide (the 700 mm plate Indeterminate), or the floor is taken without charging its volume (the 3 m plate passes); why_new=pass-2 review P2-6 / red team; seam=SLIDE_SLAB_MIN_MM; no_claim=the kernel's accuracy at that slab
    #[test]
    fn a_large_flush_plate_takes_the_thinnest_slab_within_the_allowance() {
        let plate = |side: f64| {
            [
                ([0.0, 0.0, -10.0], [3.0 * side, side, 0.0]),
                ([0.0, 0.0, 0.0], [side, side, 5.0]),
            ]
        };
        // 700 × 700 mm: ε = 1/(24·490000) < 1e-7; the 1e-7 slab holds ≤ 0.098 mm³.
        assert_eq!(
            slide_of(&plate(700.0), true, [1.0, 0.0, 0.0], 1000.0),
            Status::Pass
        );
        // 3 m × 3 m: even the thinnest slab could hold 1.8 mm³, over the allowance.
        assert_eq!(
            slide_of(&plate(3000.0), true, [1.0, 0.0, 0.0], 1000.0),
            Status::Indeterminate
        );
    }

    /// Member #1 (a 10 mm cube on the ground #0) leaves along `+Z` past a side neighbour
    /// the meshes cannot judge (#2, touching), three slabs across its way (#3, #4, #5) and a
    /// far part (#6).
    const STAGED_WORLD: [([f64; 3], [f64; 3]); 7] = [
        ([-50.0, -50.0, -10.0], [60.0, 60.0, 0.0]),
        ([0.0; 3], [10.0; 3]),
        ([10.0, 0.0, 0.0], [20.0, 10.0, 10.0]),
        ([-5.0, -5.0, 20.0], [15.0, 15.0, 22.0]),
        ([-5.0, -5.0, 26.0], [15.0, 15.0, 28.0]),
        ([-5.0, -5.0, 32.0], [15.0, 15.0, 34.0]),
        ([100.0, 100.0, 0.0], [110.0, 110.0, 10.0]),
    ];

    // Value: protects=the spring search's staged row judgement (meshes first, the kernel only when no planned sweep collides) returns the member scan's verdict and names the scan's obstacle — the first present member its memo holds at Fail, which depends on the order of earlier judgements; fails_when=row_verdict decides a row by another pair than the scan would, or the replay names the first present failing pair instead of the scan's (a member that failed alone earlier); why_new=the row judgement was the member scan itself; seam=none; no_claim=does not drive the search loop
    #[test]
    fn a_staged_row_judges_and_names_its_obstacle_as_the_member_scan_does() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let world = || {
            let (mut w, h) = BoxWorld::of(&STAGED_WORLD);
            w.unmeshed.push(h[2]);
            (w, h)
        };
        let (mut rb, h) = world();
        let (mut sb, sh) = world();
        assert_eq!(h, sh, "the two worlds are built alike");
        let boxes: Vec<BBox> = STAGED_WORLD.iter().map(|&(lo, hi)| bx(lo, hi)).collect();
        let rgeom = bare_geom(&d, &g, h, boxes.clone());
        let sgeom = bare_geom(&d, &g, sh, boxes);
        let rmv = rgeom.mover(&mut rb, 1);
        let smv = sgeom.mover(&mut sb, 1);
        let n = STAGED_WORLD.len();
        let (mut rmemo, mut smemo) = (PairMemo::new(n), PairMemo::new(n));
        let mut history = RowHistory::default();
        let with = |members: &[usize]| -> Vec<bool> {
            (0..n).map(|o| o == 1 || members.contains(&o)).collect()
        };
        let calls = [
            with(&[0, 2, 3, 4, 5, 6]),
            with(&[0, 5]),
            with(&[0, 4, 5]),
            with(&[0, 2, 6]),
        ];
        let mut seen = Vec::new();
        for (i, present) in calls.iter().enumerate() {
            let before = (rb.booleans, sb.booleans);
            let reference = member_from_pairs(&mut rmemo, 1, present, Status::Pass, |o| {
                rgeom.pair_pruned(&mut rb, &rmv, 1, 0, o)
            });
            let staged = sgeom.row_verdict(&mut sb, &mut smemo, 1, present, Status::Pass, &|o| {
                sgeom.mover_specs(&smv, 1, 0, o, &[])
            });
            assert_eq!(staged, reference, "judgement {i}");
            if i == 0 {
                assert!(
                    sb.booleans == before.1 && rb.booleans > before.0,
                    "a slab proven on the meshes decides the row before the kernel measures the side neighbour ({before:?} → {}, {})",
                    rb.booleans,
                    sb.booleans
                );
            }
            let mut obstacle = None;
            if staged == Status::Fail {
                history.calls.push(bits_of(present));
                let named =
                    (0..n).find(|&o| o != 1 && present[o] && rmemo.get(1, o) == Some(Status::Fail));
                obstacle =
                    sgeom.replayed_obstacle(&mut sb, &mut smemo, &mut history, 1, present, &|o| {
                        sgeom.mover_specs(&smv, 1, 0, o, &[])
                    });
                assert_eq!(obstacle, named, "judgement {i}");
            }
            seen.push((staged, obstacle));
        }
        // #4 failed on the meshes in the first judgement, but the scan met #5 alone first:
        // its memo names #5 when both are present.
        assert_eq!(
            seen,
            [
                (Status::Fail, Some(3)),
                (Status::Fail, Some(5)),
                (Status::Fail, Some(5)),
                (Status::Pass, None),
            ]
        );
        for o in 0..n {
            if let Some(st) = rmemo.get(1, o) {
                assert_eq!(smemo.get(1, o), Some(st), "pair (1, {o})");
            }
        }
        assert!(
            sb.booleans <= rb.booleans,
            "{} > {}",
            sb.booleans,
            rb.booleans
        );
    }

    // Value: protects=an L-shaped withdrawal's pair with its printed screw mate judges the second leg against the mate's whole body, and a staged pair (and the pair of what goes along) judges as the reference pair does; fails_when=mover_specs drops or misplaces the uncarved departure, or pair_value differs from pair_pruned + uncarved_departure / the sweeps one by one; why_new=the screw-mate departure was added inside the member scan's closure; seam=none; no_claim=does not build screw thread cuts
    #[test]
    fn an_l_shaped_pair_judges_its_screw_mate_after_the_bend_as_the_reference_does() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let (mut rb, h) = BoxWorld::of(&STAGED_WORLD);
        let (mut sb, sh) = BoxWorld::of(&STAGED_WORLD);
        let boxes: Vec<BBox> = STAGED_WORLD.iter().map(|&(lo, hi)| bx(lo, hi)).collect();
        let bent = Candidate {
            axis: [1.0, 0.0, 0.0],
            retraction: 30.0,
            pre: Some(([0.0, 0.0, 1.0], 12.0)),
        };
        let geom = |h: Vec<Handle>| {
            let mut geom = bare_geom(&d, &g, h, boxes.clone());
            geom.cands[1] = vec![bent];
            geom
        };
        let (rgeom, sgeom) = (geom(h), geom(sh));
        let (rmv, smv) = (rgeom.mover(&mut rb, 1), sgeom.mover(&mut sb, 1));
        let screws = [SpringScrew {
            hole: 2,
            thread: 1,
            turns: true,
            disengagement: None,
        }];
        let mate = sgeom.mover_specs(&smv, 1, 0, 2, &screws);
        assert_eq!(mate.sweeps.len(), 4);
        assert_eq!(
            mate.sweeps[3].key(),
            sgeom
                .uncarved_spec(1, 2, ([0.0, 0.0, 1.0], 12.0), &bent)
                .key()
        );
        assert_eq!(sgeom.mover_specs(&smv, 1, 0, 3, &screws).sweeps.len(), 3);
        let mut corners = Corners::new();
        for o in [0, 2, 3, 4, 6] {
            let mut reference = rgeom.pair_pruned(&mut rb, &rmv, 1, 0, o);
            if o == 2 && reference != Status::Fail {
                reference = worst(
                    reference,
                    rgeom.uncarved_departure(&mut rb, 1, 2, ([0.0, 0.0, 1.0], 12.0), &bent),
                );
            }
            let specs = sgeom.mover_specs(&smv, 1, 0, o, &screws);
            assert_eq!(
                sgeom.pair_value(&mut sb, &specs, &mut corners),
                reference,
                "pair (1, {o})"
            );
            // #6 goes along with #1.
            let (ralong, salong) = (
                rgeom.mover_along(&mut rb, 6, 1),
                sgeom.mover_along(&mut sb, 6, 1),
            );
            let specs = rgeom.specs_along(&ralong, 6, (1, 0), o);
            assert_eq!(specs.sweeps[0].from, SweepFrom::Seat(rgeom.handles[6]));
            let reference = rgeom.sweeps_until_fail(&mut rb, &specs.sweeps);
            let specs = sgeom.specs_along(&salong, 6, (1, 0), o);
            assert_eq!(
                sgeom.pair_value(&mut sb, &specs, &mut corners),
                reference,
                "along (6, {o})"
            );
        }
    }

    // Value: protects=the second leg of an L-shaped withdrawal (a fastener exit's sideways leg) is judged against the screw mate's WHOLE body, in the reference pair and its mesh twin alike; fails_when=pair_specs / pair_mesh sweep the corner leg against the hole part with its thread zone cut away (material the leg drags through the exempt teeth is never seen, a false clear); why_new=only the spring search's mover_specs added a whole-body departure, the pair itself (and the main search) kept the exemption past the bend; seam=none; no_claim=does not build real thread cuts (a stand-in cut box)
    #[test]
    fn an_l_shaped_pair_judges_its_corner_leg_against_the_whole_hole_part() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        // #1 the screw member; #2 its hole part, whose arm lies across the second leg only
        // (the first leg lifts #1 to z 12..22, the second carries it toward +X); #3 the hole
        // part with its "thread zone" cut away — standing in for a cut that holds the arm.
        let world: [([f64; 3], [f64; 3]); 4] = [
            ([-50.0, -50.0, -10.0], [60.0, 60.0, 0.0]),
            ([0.0; 3], [10.0; 3]),
            ([15.0, 0.0, 14.0], [20.0, 10.0, 18.0]),
            ([200.0, 200.0, 200.0], [201.0, 201.0, 201.0]),
        ];
        let (mut b, h) = BoxWorld::of(&world);
        let boxes: Vec<BBox> = world.iter().map(|&(lo, hi)| bx(lo, hi)).collect();
        let mut geom = bare_geom(&d, &g, h.clone(), boxes.clone());
        geom.cands[1] = vec![Candidate {
            axis: [1.0, 0.0, 0.0],
            retraction: 30.0,
            pre: Some(([0.0, 0.0, 1.0], 12.0)),
        }];
        geom.screw_cuts.push(ScrewCut {
            connector: 0,
            hole: 2,
            screw: 1,
            // Into the hole is -Z: the first leg (+Z) is the screw's way out.
            axis: [0.0, 0.0, -1.0],
            origin: [0.0; 3],
            out: (h[3], trusted_box(&boxes[3])),
            deeper: None,
        });
        let mv = geom.mover(&mut b, 1);
        let specs = geom.pair_specs(&mv, 1, 0, 2);
        assert_eq!(specs.sweeps.len(), 3);
        assert!(
            specs.sweeps[..2].iter().all(|s| s.stat == h[3]),
            "the first leg keeps the thread-zone exemption"
        );
        let corner = &specs.sweeps[2];
        assert_eq!(
            (corner.from, corner.stat),
            (SweepFrom::corner(h[1], [0.0, 0.0, 1.0], 12.0), h[2]),
            "the second leg sweeps the whole bodies"
        );
        assert_eq!(geom.pair_pruned(&mut b, &mv, 1, 0, 2), Status::Fail);
        // The mesh twin decides the same pair alike.
        let (mut sb, sh) = BoxWorld::of(&world);
        let mut sgeom = bare_geom(&d, &g, sh.clone(), boxes.clone());
        sgeom.cands = geom.cands.clone();
        sgeom.screw_cuts.push(ScrewCut {
            out: (sh[3], trusted_box(&boxes[3])),
            ..geom.screw_cuts[0]
        });
        let smv = sgeom.mover(&mut sb, 1);
        let mut memos = vec![PairMemo::new(world.len())];
        let mut pending = PendingPairs::new(world.len());
        sgeom.prefill_tasks(&mut sb, &mut memos, &mut pending, &smv, 1, vec![(0, 2)]);
        assert_eq!(memos[0].get(1, 2), Some(Status::Fail));
    }

    /// [`LocatedGeom::plan_sweeps`] as it prepared the sweeps before it meshed them together:
    /// one by one in order, each building its corner and meshing its bodies before the next
    /// — the reference of the batch.
    fn plan_sweeps_one_by_one<'s>(
        geom: &LocatedGeom,
        backend: &mut impl GeometryBackend,
        specs: impl Iterator<Item = &'s SweepSpec>,
        corners: &mut Corners,
    ) {
        let mut seen = std::collections::BTreeSet::new();
        let mut tasks = Vec::new();
        for spec in specs {
            let key = spec.key();
            if geom.sweeps.get(&key).is_some() || geom.plans.has(&key) || !seen.insert(key) {
                continue;
            }
            let meshed = match spec.from {
                SweepFrom::Corner(..) => geom.corner_meshes.get(&spec.from),
                SweepFrom::Seat(_) => None,
            };
            let moving = match meshed {
                Some(_) => None,
                None => match corner_of(backend, corners, spec.from) {
                    Ok(h) => Some(h),
                    Err(()) => {
                        geom.sweeps.set(key, Status::Indeterminate);
                        continue;
                    }
                },
            };
            let open = gate_window(
                spec.mbox.as_ref(),
                spec.sbox.as_ref(),
                spec.axis,
                spec.travel,
                spec.samples,
            );
            if open.is_none() {
                geom.sweeps.set(key, Status::Pass);
                continue;
            }
            if !crate::collide::enabled() {
                continue;
            }
            let mi = match (meshed, moving) {
                (Some(mesh), _) => mesh,
                (None, Some(h)) => {
                    let mesh = backend.collision_mesh(h);
                    if let SweepFrom::Corner(..) = spec.from {
                        geom.corner_meshes.set(spec.from, mesh.clone());
                    }
                    mesh
                }
                (None, None) => None,
            };
            let Some(mi) = mi else {
                continue;
            };
            let Some(si) = backend.collision_mesh(spec.stat) else {
                continue;
            };
            tasks.push((*spec, key, mi, si));
        }
        geom.plan_tasks(tasks);
    }

    // Value: protects=the mesh plans of a batch of sweeps, their bodies meshed together when nothing is left to build, are the plans of the sweeps prepared one by one — the same verdicts, plans and corner meshes, the same bodies meshed — straight or L-shaped (corners to build: one by one, as before); fails_when=plan_sweeps pairs a mesh with the wrong sweep, meshes a static body the one-by-one order would not (one whose moving body has no mesh), or batches while a corner is still to be built; why_new=the sweeps were meshed one by one; seam=GeometryBackend::collision_meshes; no_claim=the kernel's own mesh batch (datum-occt separation_local.rs)
    #[test]
    fn sweeps_meshed_together_plan_as_sweeps_meshed_one_by_one() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let boxes: Vec<BBox> = STAGED_WORLD.iter().map(|&(lo, hi)| bx(lo, hi)).collect();
        let n = STAGED_WORLD.len();
        let bent = Candidate {
            axis: [1.0, 0.0, 0.0],
            retraction: 30.0,
            pre: Some(([0.0, 0.0, 1.0], 12.0)),
        };
        for slot in [None, Some(bent)] {
            let world = || {
                let (mut w, h) = BoxWorld::of(&STAGED_WORLD);
                w.unmeshed.push(h[2]);
                w.unmeshed.push(h[1]);
                (w, h)
            };
            let (mut rb, h) = world();
            let (mut sb, sh) = world();
            assert_eq!(h, sh, "the two worlds are built alike");
            let geom = |h: Vec<Handle>| {
                let mut geom = bare_geom(&d, &g, h, boxes.clone());
                if let Some(c) = slot {
                    geom.cands[1] = vec![c];
                }
                geom
            };
            let (rgeom, sgeom) = (geom(h.clone()), geom(sh));
            // Member #1 unmeshable first (nothing but gates), then meshed.
            for unmeshable in [true, false] {
                if !unmeshable {
                    rb.unmeshed.retain(|&x| x != h[1]);
                    sb.unmeshed.retain(|&x| x != h[1]);
                }
                let (rmv, smv) = (rgeom.mover(&mut rb, 1), sgeom.mover(&mut sb, 1));
                let pairs = |geom: &LocatedGeom, mv: &Mover| -> Vec<(usize, PairSpecs)> {
                    (0..n)
                        .filter(|&o| o != 1)
                        .map(|o| (o, geom.mover_specs(mv, 1, 0, o, &[])))
                        .collect()
                };
                let (rp, sp) = (pairs(&rgeom, &rmv), pairs(&sgeom, &smv));
                let (mut rc, mut sc) = (Corners::new(), Corners::new());
                let rounds = rp.iter().map(|(_, p)| p.sweeps.len()).max().unwrap_or(0);
                for round in 0..rounds {
                    plan_sweeps_one_by_one(
                        &rgeom,
                        &mut rb,
                        rp.iter()
                            .filter(|(_, p)| rgeom.pair_known(p) != Some(Status::Fail))
                            .filter_map(|(_, p)| p.sweeps.get(round)),
                        &mut rc,
                    );
                }
                sgeom.plan_pairs(&mut sb, &sp, &mut sc);
                let what = format!("{slot:?}, member #1 unmeshable: {unmeshable}");
                assert_eq!(
                    *sgeom.sweeps.0.lock().expect("memo"),
                    *rgeom.sweeps.0.lock().expect("memo"),
                    "{what}"
                );
                assert_eq!(
                    *sgeom.plans.0.lock().expect("memo"),
                    *rgeom.plans.0.lock().expect("memo"),
                    "{what}"
                );
                let corner_meshes = |geom: &LocatedGeom| -> Vec<(SweepFrom, Option<usize>)> {
                    geom.corner_meshes
                        .0
                        .lock()
                        .expect("memo")
                        .iter()
                        .map(|(f, m)| (*f, m.as_ref().map(|m| m.mesh.triangle_count())))
                        .collect()
                };
                assert_eq!(corner_meshes(&sgeom), corner_meshes(&rgeom), "{what}");
                let set =
                    |v: &[Handle]| v.iter().copied().collect::<std::collections::BTreeSet<_>>();
                assert_eq!(
                    set(&sb.meshed),
                    set(&rb.meshed),
                    "{what}: the same bodies meshed"
                );
                assert!(
                    unmeshable
                        || !rgeom.plans.0.lock().expect("memo").is_empty()
                        || rgeom
                            .sweeps
                            .0
                            .lock()
                            .expect("memo")
                            .values()
                            .any(|s| *s == Status::Fail),
                    "{what}: the meshes judged something"
                );
            }
        }
    }

    // Value: protects=the deferred kernel halves' clips, built together through the boolean batch, are the bodies the one-by-one clips gave (a clip that cannot be built or leaves nothing measurable keeps the whole body); fails_when=clip_bodies pairs a result with the wrong body, skips a clip, or keeps a clip the serial check refused; why_new=the clips were built one by one; seam=GeometryBackend::booleans; no_claim=the kernel's own boolean batch (datum-occt boolean_batch.rs)
    #[test]
    fn clips_built_together_are_the_clips_built_one_by_one() {
        let clips_of = |h: &[Handle]| {
            vec![
                (h[1], bx([-1.0, -1.0, 5.0], [11.0, 11.0, 20.0])),
                (h[0], bx([0.0, 0.0, -3.0], [10.0, 10.0, 0.0])),
                (h[3], bx([200.0, 200.0, 200.0], [201.0, 201.0, 201.0])),
                (h[6], bx([100.0, 100.0, 0.0], [105.0, 105.0, 10.0])),
                (h[1], bx([-1.0, -1.0, 5.0], [11.0, 11.0, 20.0])),
            ]
        };
        for clips_on in [true, false] {
            let (mut rb, h) = BoxWorld::of(&STAGED_WORLD);
            let (mut sb, sh) = BoxWorld::of(&STAGED_WORLD);
            rb.clips = clips_on;
            sb.clips = clips_on;
            let serial: Vec<(bool, Option<[u64; 6]>)> = clips_of(&h)
                .iter()
                .map(|(x, b)| {
                    let c = clip_to(&mut rb, *x, b).unwrap_or(*x);
                    (c == *x, rb.measure_bbox(c).ok().as_ref().map(box_bits))
                })
                .collect();
            let clips = clips_of(&sh);
            let batch: Vec<(bool, Option<[u64; 6]>)> = clip_bodies(&mut sb, &clips)
                .into_iter()
                .zip(&clips)
                .map(|(c, (x, _))| (c == *x, sb.measure_bbox(c).ok().as_ref().map(box_bits)))
                .collect();
            assert_eq!(batch, serial, "clips {clips_on}");
            assert_eq!(
                serial.iter().filter(|(whole, _)| !whole).count(),
                if clips_on { 5 } else { 0 },
                "clips {clips_on}"
            );
        }
    }

    /// `h` cut down to the box `b` by the serial calls (box, move, intersect), as
    /// [`clip_bodies`] clipped one body after the other before its batch; an error when the
    /// clip cannot be built or leaves nothing measurable — the reference of the batch.
    fn clip_to(backend: &mut impl GeometryBackend, h: Handle, b: &BBox) -> GeometryResult<Handle> {
        let c = backend
            .box3(
                b.max[0] - b.min[0],
                b.max[1] - b.min[1],
                b.max[2] - b.min[2],
            )
            .and_then(|bx| backend.translate(bx, b.min[0], b.min[1], b.min[2]))
            .and_then(|bx| backend.intersect(h, bx))?;
        match backend.measure_bbox(c) {
            Ok(cb) if (0..3).all(|k| cb.min[k].is_finite() && cb.max[k] >= cb.min[k]) => Ok(c),
            _ => Err(crate::geom::GeometryError::new(
                "the clip is empty or unmeasurable",
            )),
        }
    }

    /// [`resolve_offsets`] as it measured one sample after another (its kernel calls in
    /// their order, stopping at the first failing sample) — the reference of the batch.
    fn scanned_offsets(
        backend: &mut impl GeometryBackend,
        moving: Handle,
        axis: [f64; 3],
        offsets: &[f64],
        stat: Handle,
        allowance: f64,
    ) -> Status {
        if offsets.is_empty() {
            return Status::Pass;
        }
        let mark = backend.arena_mark();
        let mut saw_indeterminate = false;
        let (mut moving, mut stat) = (moving, stat);
        if let (Some(a), Some(b)) = (member_box(backend, moving), member_box(backend, stat)) {
            let m = SWEEP_CLIP_MARGIN_MM;
            let (t_lo, t_hi) = offsets
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &t| {
                    (lo.min(t), hi.max(t))
                });
            let (s0, s1) = (shifted_box(&a, axis, t_lo), shifted_box(&a, axis, t_hi));
            let col = BBox {
                min: std::array::from_fn(|k| s0.min[k].min(s1.min[k]) - m),
                max: std::array::from_fn(|k| s0.max[k].max(s1.max[k]) + m),
            };
            let span = |k: usize| {
                let (u, v) = (-t_lo * axis[k], -t_hi * axis[k]);
                (u.min(v), u.max(v))
            };
            let near = BBox {
                min: std::array::from_fn(|k| (b.min[k] - m + span(k).0).max(a.min[k])),
                max: std::array::from_fn(|k| (b.max[k] + m + span(k).1).min(a.max[k])),
            };
            let vol = |x: &BBox| {
                (0..3)
                    .map(|k| (x.max[k] - x.min[k]).max(0.0))
                    .product::<f64>()
            };
            if t_lo.is_finite() && t_hi.is_finite() {
                if vol(&b) > 4.0 * vol(&col) {
                    if let Ok(c) = clip_to(backend, stat, &col) {
                        stat = c;
                    }
                }
                if (0..3).all(|k| near.max[k] > near.min[k]) && vol(&a) > 4.0 * vol(&near) {
                    if let Ok(c) = clip_to(backend, moving, &near) {
                        moving = c;
                    }
                }
            }
        }
        let st = (|| {
            for &offset in offsets {
                let Ok(h) = translate_sample(backend, moving, axis, offset) else {
                    saw_indeterminate = true;
                    continue;
                };
                match backend.common_volume(h, stat) {
                    Ok(v) => match decide_overlap(v, allowance) {
                        Status::Fail => return Status::Fail,
                        Status::Indeterminate => saw_indeterminate = true,
                        Status::Pass => {}
                    },
                    Err(_) => saw_indeterminate = true,
                }
            }
            if saw_indeterminate {
                Status::Indeterminate
            } else {
                Status::Pass
            }
        })();
        let _ = backend.arena_truncate(mark);
        st
    }

    // Value: protects=a sweep's kernel half measured as one batch (the clipped bodies' common volumes, read in order up to the first failing sample) is the one-by-one measurement's verdict with the same kernel calls — a Fail mid-way, a knife-edge or unmeasurable sample, an empty half, the clip of a big static body; fails_when=resolve_offsets places a sample otherwise than translate_sample (the seat placed, an offset's sign), reads past the first failing sample or drops an error, or clips otherwise than the reference; why_new=the kernel half measured its samples one after another; seam=GeometryBackend::pair_queries_until (the default here: serial with the stop); no_claim=does not run the OCCT batch
    #[test]
    fn a_kernel_half_measured_as_one_batch_is_the_sample_by_sample_verdict() {
        let world = [
            ([0.0; 3], [10.0; 3]),
            ([-5.0, -5.0, 20.0], [15.0, 15.0, 22.0]),
            ([-50.0, -50.0, -10.0], [60.0, 60.0, 0.0]),
            ([10.0, 0.0, 0.0], [20.0, 10.0, 10.0]),
            ([9.9, 0.0, 0.0], [20.0, 10.0, 1.0]),
        ];
        let mut seen = std::collections::BTreeSet::new();
        for stat in 1..=world.len() {
            for axis in [[0.0, 0.0, 1.0], [0.6, 0.0, 0.8]] {
                for offsets in [
                    vec![25.0, 20.0, 15.0, 10.0, 5.0, 0.0],
                    vec![30.0, 12.0, 0.0],
                    vec![5.0, 0.0],
                    vec![0.0],
                    vec![f64::NAN, 4.0],
                    vec![],
                ] {
                    for allowance in [PRESS_FIT_ALLOWANCE, 0.0] {
                        let (mut rb, h) = BoxWorld::of(&world);
                        let (mut sb, sh) = BoxWorld::of(&world);
                        rb.clips = true;
                        sb.clips = true;
                        // #5: a body that is no box (unmeasurable, unclippable).
                        let odd = rb.cylinder(4.0, 4.0).expect("cylinder");
                        assert_eq!(sb.cylinder(4.0, 4.0).expect("cylinder"), odd);
                        let pick = |h: &[Handle]| if stat < world.len() { h[stat] } else { odd };
                        let reference =
                            scanned_offsets(&mut rb, h[0], axis, &offsets, pick(&h), allowance);
                        let batched =
                            resolve_offsets(&mut sb, sh[0], axis, &offsets, pick(&sh), allowance);
                        assert_eq!(
                            batched, reference,
                            "static #{stat}, axis {axis:?}, offsets {offsets:?}, allowance {allowance}"
                        );
                        assert_eq!(sb.booleans, rb.booleans, "the same kernel calls");
                        assert_eq!(
                            sb.arena_mark().len,
                            rb.arena_mark().len,
                            "the arena as it was"
                        );
                        seen.insert(format!("{reference:?}"));
                    }
                }
            }
        }
        assert_eq!(seen.len(), 3, "every verdict met: {seen:?}");
    }

    // Value: protects=a row's deferred pairs judged with their kernel halves measured together (one batch, read in the scan's order) judge, stop and memoize as the pairs judged one by one do; fails_when=pair_values reads a half off another sweep's answers, misses a half an earlier sweep shares, judges on past the first failing pair, drops a plan's indeterminate flag, or leaves a sweep memoized otherwise than pair_value would; why_new=the deferred pairs were judged one by one; seam=GeometryBackend::pair_queries_until (the default here: serial with the stop); no_claim=does not run the OCCT batch
    #[test]
    fn a_rows_kernel_halves_measured_together_judge_as_the_pairs_one_by_one() {
        let d = design_of(BOLTED);
        let g = build_graph(&d);
        let boxes: Vec<BBox> = STAGED_WORLD.iter().map(|&(lo, hi)| bx(lo, hi)).collect();
        let mut seen = std::collections::BTreeSet::new();
        for order in [
            vec![0, 2, 3, 4, 5, 6],
            vec![6, 2, 0],
            vec![2, 6, 6, 0, 5, 3],
            vec![4, 3],
        ] {
            for (spread, flagged) in [(false, false), (true, false), (true, true)] {
                let (mut rb, h) = BoxWorld::of(&STAGED_WORLD);
                let (mut sb, sh) = BoxWorld::of(&STAGED_WORLD);
                rb.clips = true;
                sb.clips = true;
                let rgeom = bare_geom(&d, &g, h, boxes.clone());
                let sgeom = bare_geom(&d, &g, sh, boxes.clone());
                let (rmv, smv) = (rgeom.mover(&mut rb, 1), sgeom.mover(&mut sb, 1));
                let specs = |geom: &LocatedGeom, mv: &Mover| -> Vec<(usize, PairSpecs)> {
                    order
                        .iter()
                        .map(|&o| (o, geom.mover_specs(mv, 1, 0, o, &[])))
                        .collect()
                };
                let (rp, sp) = (specs(&rgeom, &rmv), specs(&sgeom, &smv));
                // The meshes left samples of every sweep to the kernel (planned alike).
                for (geom, pairs) in [(&rgeom, &rp), (&sgeom, &sp)] {
                    for (i, spec) in pairs.iter().flat_map(|(_, p)| &p.sweeps).enumerate() {
                        let t = spec.travel;
                        let offsets = match spread {
                            true => vec![t, 0.75 * t, 0.5 * t, 0.25 * t, 0.0],
                            false => vec![0.5 * t],
                        };
                        let indeterminate = flagged && i % 2 == 1;
                        geom.plans.set(
                            spec.key(),
                            MeshSweep::Pending {
                                offsets,
                                indeterminate,
                            },
                        );
                    }
                }
                let mut corners = Corners::new();
                let mut reference = Vec::new();
                for (_, p) in &rp {
                    let st = rgeom.pair_value(&mut rb, p, &mut corners);
                    reference.push(st);
                    if st == Status::Fail {
                        break;
                    }
                }
                let mut corners = Corners::new();
                let batched = sgeom.pair_values(&mut sb, &sp, &mut corners);
                let case = format!("order {order:?}, spread {spread}, flagged {flagged}");
                assert_eq!(batched, reference, "{case}");
                for spec in rp.iter().flat_map(|(_, p)| &p.sweeps) {
                    let key = spec.key();
                    assert_eq!(sgeom.sweeps.get(&key), rgeom.sweeps.get(&key), "{case}");
                }
                assert!(
                    sb.booleans <= rb.booleans,
                    "{case}: {} > {}",
                    sb.booleans,
                    rb.booleans
                );
                seen.extend(reference.iter().map(|st| format!("{st:?}")));
            }
        }
        assert_eq!(seen.len(), 3, "every verdict met: {seen:?}");
    }

    /// The mesh half of a sweep as one scan reads it, each sample judged when the scan
    /// reaches it — [`mesh_sweep_plan`] before its judging ran ahead, kept as the reference.
    #[allow(clippy::too_many_arguments)]
    fn scanned_plan(
        mi: &crate::collide::MeshInstance,
        si: &crate::collide::MeshInstance,
        mbox: Option<&BBox>,
        sbox: Option<&BBox>,
        axis: [f64; 3],
        retraction: f64,
        samples: usize,
        excused: bool,
        allowance: f64,
    ) -> MeshSweep {
        use crate::collide::{Quick, Verdict};
        let Some((gate, window)) = gate_window(mbox, sbox, axis, retraction, samples) else {
            return MeshSweep::Pending {
                offsets: Vec::new(),
                indeterminate: false,
            };
        };
        let mut indeterminate = false;
        let mut clear: Option<(f64, f64)> = None;
        // Deeper than the band, not yet proven: (sample index, how deep, offset).
        let mut deep: Vec<(usize, f64, f64)> = Vec::new();
        let mut attempts = 0usize;
        let mut tried: Vec<usize> = Vec::new();
        let mut offsets: Vec<f64> = Vec::new();
        for s in window {
            let offset = sample_offset(retraction, samples, s);
            if !offset.is_finite() {
                indeterminate = true;
                continue;
            }
            if offset == 0.0 && excused {
                continue;
            }
            if let Some((a, b)) = gate {
                if box_separation(&shifted_box(a, axis, offset), b).is_some() {
                    continue;
                }
            }
            if clear.is_some_and(|(lo, hi)| offset > lo && offset < hi) {
                continue;
            }
            let moved = mi.moved(&crate::assembly::Transform::translation(
                axis[0] * offset,
                axis[1] * offset,
                axis[2] * offset,
            ));
            match crate::collide::judge_quick(&moved, si, allowance, MESH_DISTANCE_CAP_MM) {
                Quick::Done(Verdict::Apart(d)) => {
                    // `d` is the REAL solids' gap (the judge subtracts both meshes' deviations
                    // from the meshes' gap): a translation shorter than it cannot close it.
                    if d > SWEEP_CLEAR_EPS {
                        clear = Some((offset - d, offset + d));
                    }
                }
                Quick::Done(Verdict::Touch) => {}
                Quick::Done(Verdict::Collide) => return MeshSweep::Fail,
                Quick::Done(Verdict::Unsure) => offsets.push(offset),
                Quick::Deep(depth) => {
                    // A deep pose is proven at once (a part driven into another); a shallower one
                    // waits — the sweep's deepest is proven first.
                    if depth > MESH_PROVE_AT_ONCE_MM && attempts < MESH_PROOF_ATTEMPTS {
                        attempts += 1;
                        if crate::collide::judge(&moved, si, allowance, MESH_DISTANCE_CAP_MM)
                            == Verdict::Collide
                        {
                            return MeshSweep::Fail;
                        }
                        tried.push(s);
                    }
                    deep.push((s, depth, offset));
                }
            }
        }
        // The deep poses, deepest first: the first proven collision fails the sweep. A pose
        // that cannot be proven — a thin overlap — rarely has a provable shallower neighbour,
        // so after a few failed proofs the rest go to the kernel.
        deep.sort_by(|x, y| y.1.total_cmp(&x.1).then(x.0.cmp(&y.0)));
        for &(s, _, offset) in &deep {
            if attempts >= MESH_PROOF_ATTEMPTS {
                break;
            }
            if tried.contains(&s) {
                continue;
            }
            attempts += 1;
            let moved = mi.moved(&crate::assembly::Transform::translation(
                axis[0] * offset,
                axis[1] * offset,
                axis[2] * offset,
            ));
            if crate::collide::judge(&moved, si, allowance, MESH_DISTANCE_CAP_MM)
                == Verdict::Collide
            {
                return MeshSweep::Fail;
            }
        }
        // The kernel's samples, the deepest first (any failing one fails the sweep, so the
        // order only decides how soon), then the undecided ones in sweep order.
        let mut out: Vec<f64> = deep.iter().map(|&(_, _, o)| o).collect();
        out.extend(offsets);
        MeshSweep::Pending {
            offsets: out,
            indeterminate,
        }
    }

    // Value: protects=a mesh sweep planned with its samples judged ahead (several judged together, read in order) is the one-at-a-time scan's plan bit for bit — the Fail, the kernel's offsets in their order and the indeterminate flag; fails_when=a sample judged ahead is read where the scan skips it (a stretch proven clear by a sample read before it), a proof is tried that the scan would not try, or a round loses or repeats a sample; why_new=mesh_sweep_plan judged one sample at a time; seam=none; no_claim=does not compare the meshes with the kernel
    #[test]
    fn a_plan_judged_ahead_is_the_scanned_plan_bit_for_bit() {
        let mbox = bx([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let mi = box_mesh(&mbox);
        // Fail, the kernel left samples, clear, indeterminate.
        let mut kinds = [0usize; 4];
        for gap in [-6.0, -0.6, -0.2, -0.04, 0.03, 0.4, 2.0, 9.0] {
            for (zlo, zhi) in [(-5.0, 3.0), (8.0, 60.0), (-20.0, -1.0)] {
                let sbox = bx([10.0 + gap, 2.0, zlo], [18.0 + gap, 8.0, zhi]);
                let si = box_mesh(&sbox);
                for axis in [[0.0, 0.0, 1.0], [0.6, 0.0, 0.8]] {
                    for (retraction, samples) in [(30.0, 16), (45.0, 7), (f64::INFINITY, 5)] {
                        for excused in [false, true] {
                            for allowance in [0.0, PRESS_FIT_ALLOWANCE] {
                                for gated in [true, false] {
                                    let (a, b) = match gated {
                                        true => (Some(&mbox), Some(&sbox)),
                                        false => (None, None),
                                    };
                                    let reference = scanned_plan(
                                        &mi, &si, a, b, axis, retraction, samples, excused,
                                        allowance,
                                    );
                                    for ahead in [1, 2, 3, 16] {
                                        let plan = mesh_sweep_plan(
                                            &mi, &si, a, b, axis, retraction, samples, excused,
                                            allowance, ahead,
                                        );
                                        assert_eq!(
                                            format!("{plan:?}"),
                                            format!("{reference:?}"),
                                            "gap {gap}, z {zlo}..{zhi}, axis {axis:?}, \
                                             retraction {retraction}, excused {excused}, \
                                             allowance {allowance}, gated {gated}, ahead {ahead}"
                                        );
                                    }
                                    kinds[match &reference {
                                        MeshSweep::Fail => 0,
                                        MeshSweep::Pending { offsets, .. }
                                            if !offsets.is_empty() =>
                                        {
                                            1
                                        }
                                        MeshSweep::Pending {
                                            indeterminate: false,
                                            ..
                                        } => 2,
                                        MeshSweep::Pending { .. } => 3,
                                    }] += 1;
                                }
                            }
                        }
                    }
                }
            }
        }
        assert!(
            kinds.iter().all(|&k| k > 0),
            "every kind of plan met: {kinds:?}"
        );
    }
}
