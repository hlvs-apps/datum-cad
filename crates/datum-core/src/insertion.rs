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
//! ## Determinism
//!
//! The ground is placed first; at each step the not-yet-placed parts are scanned in
//! ascending member order and the FIRST clear one is placed; samples run from the
//! retracted start to the seat in a fixed count. Everything is a `Vec`, never a
//! `HashMap`. Finiteness is validated before any coordinate reaches the kernel (a
//! NaN/Inf can FAULT OCCT).

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use crate::geom::{
    lower_with_placements, placement_of, GeometryBackend, GeometryResult, Handle, Placements,
};
use crate::ir::{ConnectorKind, Design};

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
fn sample_count(travel: f64) -> usize {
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
/// Lowers the design ONCE with [`lower_with_placements`] (the SOLVED transforms),
/// reusing the same placed handles the assembly-collision / accessibility checks
/// measure. Generic over any [`GeometryBackend`]; with the dependency-free
/// [`crate::geom::StubBackend`] every overlap measurement is a backend error, so no
/// part can be confidently cleared once another is placed => the result is
/// `Indeterminate` (never a silent "assemblable"). Deterministic.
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
/// its overlap is a collision like any other (review 9).
pub fn solve_order_with(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
) -> InsertionOrder {
    let n = graph.parts.len();
    if n == 0 {
        return InsertionOrder {
            outcome: OrderOutcome::Ordered,
            order: Vec::new(),
            blocked: Vec::new(),
            detail: "no assembly members to order".to_string(),
        };
    }

    // An assembly with LOCATED (frame-mated) connectors inserts each such part along
    // its own mate axis — a general direction, not `+Z` — via the disassembly search
    // below. A legacy-only assembly takes the exact historical `+Z` path.
    if design
        .connectors
        .iter()
        .any(|c| crate::assembly::connector_is_located(design, c))
    {
        return solve_order_located(design, graph, solved, backend, uncertified);
    }

    // Build the assembly once, capturing each member's placed (SEATED) handle — the
    // same lowering the collision / accessibility checks use, so geometry and
    // positions agree by construction.
    let placements = match lower_with_placements(design, backend) {
        Ok((_root, placements)) => placements,
        Err(diags) => {
            let detail = diags
                .first()
                .map(|d| format!("geometry could not be built: {}", d.message))
                .unwrap_or_else(|| "geometry could not be built".to_string());
            // No geometry => no sample can be measured => cannot confirm an order.
            return InsertionOrder {
                outcome: OrderOutcome::Indeterminate,
                order: Vec::new(),
                blocked: (0..n).collect(),
                detail,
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
                    order: Vec::new(),
                    blocked: (0..n).collect(),
                    detail: format!(
                        "insertion order is indeterminate: part #{m} has a non-pure-translation \
                         solved placement (a rotation or a non-finite transform), so a single \
                         straight +Z insertion axis is not sound; not silently reported as \
                         assemblable"
                    ),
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
                order: Vec::new(),
                blocked: (0..n).collect(),
                detail: "insertion order is indeterminate: an imported member's axial height \
                         could not be measured (no kernel, no placed handle, or a non-finite \
                         bounding box), so the retracted start cannot be established safely; \
                         not silently reported as assemblable"
                    .to_string(),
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

    // Greedy: each pass places at most one part (the first member-order part with a
    // clear insertion). At most `n` passes (one part per pass), so the loop always
    // terminates — no motion search, no backtracking.
    loop {
        let remaining: Vec<usize> = (0..n).filter(|&m| !placed[m]).collect();
        if remaining.is_empty() {
            // Every part placed: a full collision-free order exists.
            let detail = order_detail(&order_excluding_ground(&order));
            return InsertionOrder {
                outcome: OrderOutcome::Ordered,
                order,
                blocked: Vec::new(),
                detail,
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
        let mut any_indeterminate = false;
        let mut first_clear: Option<usize> = None;
        let mut first_clear_on_frontier: Option<usize> = None;
        for &candidate in &remaining {
            match insertion_status(design, graph, &placements, backend, candidate, &placed, sweep) {
                Status::Pass => {
                    if first_clear.is_none() {
                        first_clear = Some(candidate);
                    }
                    if first_clear_on_frontier.is_none()
                        && has_placed_neighbor_or_isolated(graph, candidate, &placed)
                    {
                        first_clear_on_frontier = Some(candidate);
                    }
                }
                Status::Indeterminate => any_indeterminate = true,
                Status::Fail => { /* blocked by a placed part */ }
            }
        }

        // Prefer a connector-consistent placement; fall back to any clear part so a
        // disconnected member is never stranded by the ordering preference.
        if let Some(candidate) = first_clear_on_frontier.or(first_clear) {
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
        };
    }
}

/// The insertion-order search for an assembly with LOCATED connectors: every member
/// placed by a located parent connector inserts along its mate axis (the reverse of
/// [`crate::assembly::located_withdrawal_axis`]); a legacy-placed member keeps `+Z`
/// and the pure-translation soundness guard (a rotated legacy placement — a gear
/// phase, a bayonet twist — is `Indeterminate`, exactly as before).
///
/// DISASSEMBLY greedy: starting from the fully assembled state, repeatedly REMOVE the
/// first member (member order, preferring one no remaining member depends on) whose
/// straight withdrawal is clear of every member still present; the reverse of that
/// removal sequence is the insertion order. With fixed withdrawal directions removal
/// only ever frees space, so the greedy is complete — "seat the coil, then close the
/// cover" is found whatever order the members were written in (an insertion-greedy
/// that places the cover first would strand the coil). Each step's sweep is checked
/// against exactly the members present when that part is inserted, so a found order
/// is verified step by step. Retraction per member = the whole assembly's measured
/// extent along its axis + [`RETRACTION_MARGIN_MM`]; an unmeasurable box (no kernel)
/// is `Indeterminate`, never a pass.
fn solve_order_located(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
) -> InsertionOrder {
    let n = graph.parts.len();
    let indeterminate = |detail: String| InsertionOrder {
        outcome: OrderOutcome::Indeterminate,
        order: Vec::new(),
        blocked: (0..n).collect(),
        detail,
    };
    let placements = match lower_with_placements(design, backend) {
        Ok((_root, placements)) => placements,
        Err(diags) => {
            return indeterminate(
                diags
                    .first()
                    .map(|d| format!("geometry could not be built: {}", d.message))
                    .unwrap_or_else(|| "geometry could not be built".to_string()),
            )
        }
    };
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
    // RETAINED JOINTS (W5): a member withdrawn through its parent JOINT moves the way
    // that joint is assembled — a keyed joint turns to its assembly pose first (the
    // turn itself swept against every present part), a snap joint passes its partner's
    // hooks through the CERTIFIED interference region only (OV3).
    let motions = joint_motions(
        design,
        graph,
        solved,
        &parents,
        &handles,
        backend,
        uncertified,
    );
    let extra = extra_snaps(
        design,
        graph,
        solved,
        &parents,
        &axes,
        &handles,
        backend,
        uncertified,
    );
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
    let mut present = vec![true; n];
    let mut removed_order: Vec<usize> = Vec::new();
    loop {
        let remaining: Vec<usize> = (1..n).filter(|&m| present[m]).collect();
        if remaining.is_empty() {
            let mut order = vec![0usize];
            order.extend(removed_order.iter().rev().copied());
            let detail = order_detail(&order_excluding_ground(&order));
            return InsertionOrder {
                outcome: OrderOutcome::Ordered,
                order,
                blocked: Vec::new(),
                detail,
            };
        }
        let mut any_indeterminate = false;
        let mut first_clear: Option<usize> = None;
        let mut first_clear_leaf: Option<usize> = None;
        for &m in &remaining {
            let d = axes[m];
            let (lo, _) = project(&boxes[m], d);
            let far = boxes
                .iter()
                .map(|b| project(b, d).1)
                .fold(f64::NEG_INFINITY, f64::max);
            let retraction = (far - lo).max(0.0) + RETRACTION_MARGIN_MM;
            let mut statics = Vec::new();
            let mut excused = Vec::new();
            let mut moving = handles[m];
            for o in 0..n {
                if o != m && present[o] {
                    let h = match &motions[m] {
                        JointMotion::Snap {
                            partner,
                            carved_partner: Some(c),
                            ..
                        } if *partner == o => *c,
                        _ => extra[m]
                            .partners
                            .iter()
                            .find(|(p, _)| *p == o)
                            .map(|(_, c)| *c)
                            .unwrap_or(handles[o]),
                    };
                    statics.push(h);
                    excused.push(coaxially_mated(design, graph, m, o));
                }
            }
            let mut pre = Status::Pass;
            if let Some(c) = extra[m].carved_self {
                moving = c;
            }
            if extra[m].unbuilt {
                pre = Status::Indeterminate;
            }
            match &motions[m] {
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
                    let r = crate::joint::reach_from(*loc, &boxes[m]).max(1.0);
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
            let status = if pre == Status::Fail {
                Status::Fail
            } else {
                let swept = sweep_overlap_status(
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
                match (pre, swept) {
                    (_, Status::Fail) => Status::Fail,
                    (Status::Indeterminate, _) | (_, Status::Indeterminate) => {
                        Status::Indeterminate
                    }
                    _ => Status::Pass,
                }
            };
            match status {
                Status::Pass => {
                    first_clear.get_or_insert(m);
                    // Prefer removing a part nothing still present depends on (its BFS
                    // children are gone), so the reversed order lists a part after the
                    // part it mates onto.
                    let has_dependents = (1..n).any(|c| {
                        present[c]
                            && parents[c]
                                .and_then(|ei| graph.edges.get(ei))
                                .is_some_and(|e| (e.a == m || e.b == m) && c != m)
                    });
                    if !has_dependents && first_clear_leaf.is_none() {
                        first_clear_leaf = Some(m);
                    }
                }
                Status::Indeterminate => any_indeterminate = true,
                Status::Fail => {}
            }
        }
        if let Some(m) = first_clear_leaf.or(first_clear) {
            present[m] = false;
            removed_order.push(m);
            continue;
        }
        // Only the ground is a confirmed prefix: the removed parts go in LAST.
        let order = vec![0usize];
        let (outcome, detail) = if any_indeterminate {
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
            (
                OrderOutcome::Blocked,
                format!(
                    "no insertion order: parts {} are trapped — none can be withdrawn along its \
                     mate axis without colliding with the others",
                    member_list(&remaining)
                ),
            )
        };
        return InsertionOrder {
            outcome,
            order,
            blocked: remaining,
            detail,
        };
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
    /// `(partner, the partner with its receiver's certified region carved out)` — the
    /// member is the mover of those joints.
    partners: Vec<(usize, Handle)>,
    /// The member itself with every such region of a joint it RECEIVES carved out.
    carved_self: Option<Handle>,
    /// A qualifying joint whose region could not be built (never a bypass).
    unbuilt: bool,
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
) -> Vec<ExtraSnaps> {
    let n = graph.parts.len();
    let mut out = vec![ExtraSnaps::default(); n];
    if design.joints.is_empty() {
        return out;
    }
    let resolver = design.manufacturing_resolver();
    for (m, extra) in out.iter_mut().enumerate().skip(1) {
        let parent = parents.get(m).copied().flatten();
        let d = axes[m];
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
            let Some(region) = crate::joint::certified_region(spec, deflection, &w, backend) else {
                extra.unbuilt = true;
                continue;
            };
            if m == mover {
                match backend.cut(handles[recv], region) {
                    Ok(c) => extra.partners.push((recv, c)),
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
fn joint_motions(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    parents: &[Option<usize>],
    handles: &[Handle],
    backend: &mut impl GeometryBackend,
    uncertified: &[usize],
) -> Vec<JointMotion> {
    let n = graph.parts.len();
    let mut out = vec![JointMotion::Straight; n];
    if design.joints.is_empty() {
        return out;
    }
    let resolver = design.manufacturing_resolver();
    for (m, motion) in out.iter_mut().enumerate().skip(1) {
        let Some(edge) = parents.get(m).copied().flatten().and_then(|e| graph.edges.get(e)) else {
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
                    crate::joint::JointKind::Ball => (w.z_axis(), std::f64::consts::FRAC_PI_2),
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
                                    total_angle.to_degrees(), samples, phi.to_degrees(), v, MOTION_CLEARANCE_ALLOWANCE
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
            total_angle.to_degrees(), samples, max_v, max_phi.to_degrees(),
            if saw_indeterminate { "Indeterminate" } else { "Pass" }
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
fn translate_sample(
    backend: &mut impl GeometryBackend,
    handle: Handle,
    axis: [f64; 3],
    offset: f64,
) -> Result<Handle, ()> {
    if offset == 0.0 {
        return Ok(handle);
    }
    backend
        .translate(handle, axis[0] * offset, axis[1] * offset, axis[2] * offset)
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
        return if h.is_finite() && h >= 0.0 { Some(h) } else { None };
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
        fn bounding_extent(&mut self, _h: Handle, _dx: f64, _dy: f64, _dz: f64) -> GeometryResult<f64> {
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
        assert_eq!(report.blocked, vec![1], "the over-wide pin (member #1) is blocked");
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
        assert!(!report.has_no_order(), "indeterminate is a soft, not hard, fail");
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
        assert_eq!(report.outcome, OrderOutcome::Indeterminate, "{}", report.detail);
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
        assert!((first - retraction).abs() < 1e-9, "first sample is the retracted start");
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
            lower_with_placements(&d, &mut b0).expect("BOLTED lowers on the stub");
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
        let cross = [ky * v[2] - kz * v[1], kz * v[0] - kx * v[2], kx * v[1] - ky * v[0]];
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
        assert!(approx(mapped, [1.0, 0.0, 0.0], 1e-9), "+Z maps to +X, got {mapped:?}");
    }

    #[test]
    fn align_z_to_minus_z_is_a_pi_rotation_about_canonical_plus_x() {
        // The antiparallel target −Z has no well-defined shortest-arc axis (the cross
        // product is zero), so the canonical +X is chosen and the angle is π.
        let (ax, ay, az, angle) = align_z_to([0.0, 0.0, -1.0]);
        assert_eq!((ax, ay, az), (1.0, 0.0, 0.0), "canonical +X axis");
        assert!((angle - std::f64::consts::PI).abs() < 1e-12, "angle is π, got {angle}");
        // Applying it maps +Z onto −Z.
        let mapped = rotate_vec((ax, ay, az), angle, [0.0, 0.0, 1.0]);
        assert!(approx(mapped, [0.0, 0.0, -1.0], 1e-9), "+Z maps to −Z, got {mapped:?}");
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
            assert!((alen - 1.0).abs() < 1e-9, "axis must be unit, got len {alen}");
            let mapped = rotate_vec((ax, ay, az), angle, [0.0, 0.0, 1.0]);
            assert!(approx(mapped, t, 1e-9), "+Z must map onto {t:?}, got {mapped:?}");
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
        assert_ne!(sep, Status::Pass, "the motion path must NOT wave a 0.5 mm³ overlap through");
        assert_eq!(sep, Status::Fail, "a 0.5 mm³ swept overlap is a confident foul on the motion path");

        // Inference intermediate-TWIST path: likewise a confident jam, never a silent clear.
        let mut twist = FakeBackend::with_common_volume(overlap);
        let m3 = twist.cylinder(8.0, 12.0).expect("cylinder");
        let s3 = twist.cylinder(20.0, 6.0).expect("cylinder");
        let tw = conservative_twist_clearance(
            &mut twist, m3, &[s3], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.5, 0.05,
        );
        assert_ne!(tw, Status::Pass, "the twist path must NOT wave a 0.5 mm³ overlap through");
        assert_eq!(tw, Status::Fail, "a 0.5 mm³ mid-twist overlap is a confident jam");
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
            conservative_twist_clearance(&mut clear, moving, &[stat], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.5, 0.05),
            Status::Pass,
            "an all-clear rotation is Pass"
        );
        // A confident overlap at every angle ⇒ the twist jams.
        let mut jam = FakeBackend::with_common_volume(500.0);
        let moving = jam.cylinder(8.0, 12.0).expect("cylinder");
        let stat = jam.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(&mut jam, moving, &[stat], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.5, 0.05),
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
            conservative_twist_clearance(&mut coarse, moving, &[stat], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], total, 0.1),
            Status::Pass,
            "a coarse angular step tunnels the narrow detent (the failure the M3 bound closes)"
        );

        // A fine 0.01 rad step (a small safe-step over a large radius) lands a sample IN the band
        // ⇒ a confident Fail — the mid-twist jam is caught, never a false clear.
        let mut fine = AngleBandBackend::new(band_lo, band_hi, 500.0);
        let moving = fine.cylinder(8.0, 12.0).expect("cylinder");
        let stat = fine.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(&mut fine, moving, &[stat], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], total, 0.01),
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
            conservative_twist_clearance(&mut b, moving, &[stat], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.5, 0.05),
            Status::Indeterminate,
            "no kernel ⇒ Indeterminate"
        );
        // An un-establishable angular step (would exceed the hard sample cap) is Indeterminate
        // even with an all-clear kernel — never a coarse silent Pass.
        let mut clear = FakeBackend::with_common_volume(0.0);
        let moving = clear.cylinder(8.0, 12.0).expect("cylinder");
        let stat = clear.cylinder(20.0, 6.0).expect("cylinder");
        assert_eq!(
            conservative_twist_clearance(&mut clear, moving, &[stat], [0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 1.0e6, 1.0e-6),
            Status::Indeterminate,
            "an un-honorable angular step is Indeterminate, not a coarse Pass"
        );
    }
}
