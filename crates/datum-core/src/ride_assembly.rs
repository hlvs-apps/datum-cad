//! # `ride_assembly` — how a ride's closed chain is PUT TOGETHER (W6b)
//!
//! A closed chain of retained snap joints is not assembled in its final pose (there every
//! link sits in two snaps: no part could be added one joint at a time). Physically it is
//! snapped together OPEN, one joint at a time, laid into the track, and closed with ONE
//! snap while the tensioner is at the slack end of its travel. This module proves that
//! sequence (it is the assembly of every ride's chain; the insertion-order search orders
//! the rest of the assembly — the structure — and puts the chain in LAST):
//!
//!  1. **Open chain** — link 0 alone, then each link `k = 1 … n-1` added by the single snap
//!     of joint `k` onto the free end, in the STRAIGHT layout (every joint at its neutral
//!     pose — inside every operating range): the new link (with the parts it carries)
//!     approaches along the joint's axis (a mover from its `+Z` side, a receiver from its
//!     `−Z` side) and passes the receiver's CERTIFIED interference region only (the snap,
//!     OV3), clear of every link already on the chain — the insertion search's sampled,
//!     box-gated sweep. Its force is the joint's own (`≤ max_insert`, the joint proof).
//!  2. **Into the track** — by the ride's assembly argument ([`crate::ir::RideAssembly`]):
//!     - *laid in* (the default): every link, at its final (build-phase) pose, is lowered
//!       along its own `up` into the track: its sweep from above must clear the STRUCTURE
//!       (the track, the idler, the wheels, every other non-chain part; the chain moves as
//!       one body) — `E0764`;
//!     - *dropped in* (`drop_in(direction)`): the same along ONE declared direction (a track
//!       open on that side) — `E0764`;
//!     - *threaded* (`thread_from(entry [, direction])`, an ENCLOSED channel): each link is
//!       put in at the entry station (`E0764`) and the open chain is pulled along the path,
//!       head first, until the head is back at the entry — every link certified clear of
//!       the structure along the way (`E0765`) and every joint within its range (`E0766`),
//!       with the tensioner held at its slack end ([`crate::ride_motion::check_threading`]).
//!  3. **Closing snap** (kernel-free, at `datum check`, [`crate::ride::closing_check`]) — at
//!     the tensioner's slack end the loop is shorter than the chain by the SLACK; closing
//!     the last joint lifts its mover out by the joint's insertion stroke (lip top + ball
//!     radius): the slack must give at least that (`E0762`).
//!
//! **Locked joints (W5c).** A `snap_locked` joint's collar is PARKED on its socket (its
//! pre-assembly) when its link joins the open chain, and LOCKED right after its own
//! joint's snap, before the next link: the open chain is handled locked while it is built
//! and laid in (unlocked, a Ø14 PLA snap holds only ~0.2 N). Each lock is a step of its
//! own — the collar's slide from parked up to locked, through its certified detent, clear
//! of the open chain. The closing joint's collar stays parked through the lay-in (it is
//! swept parked) and locks LAST, after the closing snap, against the whole assembly.

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle, Placements};
use crate::ir::{Design, RideAssembly};
use crate::ride::RideSetup;
use crate::ride_motion::{Carrier, ThreadCheck};

/// One step of a chain's assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainStep {
    /// The link (chain position).
    pub link: usize,
    /// Its member.
    pub member: usize,
    /// Pass / Fail (blocked) / Indeterminate.
    pub status: Status,
    /// What was shown.
    pub detail: String,
}

/// A ride's chain assembly (see the module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct ChainAssembly {
    /// The ride.
    pub ride: usize,
    /// The open-chain snaps (links 1 … n-1).
    pub snaps: Vec<ChainStep>,
    /// How the chain went into the track (the ride's assembly argument).
    pub mode: RideAssembly,
    /// The lay-in / drop-in of every link, or (threaded) each checked link's entry.
    pub lay_in: Vec<ChainStep>,
    /// The threading along the path (`thread_from`).
    pub thread: Option<ThreadCheck>,
    /// Why the chain could not be checked at all, if so.
    pub unavailable: Option<String>,
}

impl ChainAssembly {
    /// The worst status over the steps (an unavailable check is Indeterminate).
    pub fn status(&self) -> Status {
        if self.unavailable.is_some() {
            return Status::Indeterminate;
        }
        let thread = self
            .thread
            .as_ref()
            .map(|t| t.status())
            .unwrap_or(Status::Pass);
        self.snaps
            .iter()
            .chain(&self.lay_in)
            .map(|s| s.status)
            .fold(thread, crate::joint::worst)
    }

    /// One line for the insertion-order detail / the assembly report.
    pub fn summary(&self, names: &[String]) -> String {
        if let Some(why) = &self.unavailable {
            return format!("ride #{}'s chain assembly not checked: {why}", self.ride);
        }
        let name = |m: usize| {
            names
                .get(m)
                .cloned()
                .unwrap_or_else(|| format!("part #{m}"))
        };
        let mut bad: Vec<String> = self
            .snaps
            .iter()
            .chain(&self.lay_in)
            .filter(|s| s.status != Status::Pass)
            .map(|s| format!("{} {}", name(s.member), s.detail))
            .collect();
        if let Some(t) = &self.thread {
            bad.extend(thread_problems(t, names));
        }
        if bad.is_empty() {
            let into = match (&self.mode, &self.thread) {
                (RideAssembly::Thread { .. }, Some(t)) => thread_summary(t, names),
                (RideAssembly::DropIn { .. }, _) => format!(
                    "dropped into the track along the declared direction ({} links clear)",
                    self.lay_in.len()
                ),
                _ => format!(
                    "laid into the track along each link's up ({} links clear)",
                    self.lay_in.len()
                ),
            };
            // W5c: the collar locks are steps too (each right after its snap).
            let locks = self
                .snaps
                .iter()
                .filter(|s| s.detail.starts_with(LOCK_STEP))
                .count();
            let snaps = self.snaps.len() - locks;
            if locks == 0 {
                format!(
                    "ride #{}'s chain: snapped together open one joint at a time ({} snaps, each \
                     clear), {into}, closed by one snap at the tensioner's slack end",
                    self.ride, snaps,
                )
            } else {
                format!(
                    "ride #{}'s chain: snapped together open one joint at a time ({} snaps, each \
                     clear, each joint's lock collar slid into its lock right after its snap), \
                     {into}, closed by one snap at the tensioner's slack end and its collar \
                     locked last ({} collar locks, each clear)",
                    self.ride, snaps, locks,
                )
            }
        } else {
            format!(
                "ride #{}'s chain cannot be assembled: {}",
                self.ride,
                bad.join("; ")
            )
        }
    }

    /// `E0763` (a snap blocked) / `E0764` (a lay-in / drop-in / threading entry blocked) /
    /// `E0765` (a threaded link collides along the path) / `E0766` (a joint out of range
    /// while threaded) / `W0750` (not measured).
    pub fn diagnostics(&self, design: &Design, names: &[String]) -> Vec<Diagnostic> {
        let span = design
            .rides
            .get(self.ride)
            .map(|r| r.span)
            .unwrap_or(crate::span::Span::new(0, 0));
        let mode_span = match &self.mode {
            RideAssembly::LayIn => span,
            RideAssembly::DropIn { span, .. } | RideAssembly::Thread { span, .. } => *span,
        };
        let into = match self.mode {
            RideAssembly::Thread { .. } => "put into the track at the entry",
            RideAssembly::DropIn { .. } => "dropped into the track",
            RideAssembly::LayIn => "laid into the track",
        };
        let name = |m: usize| {
            names
                .get(m)
                .cloned()
                .unwrap_or_else(|| format!("part #{m}"))
        };
        let mut out = Vec::new();
        for (steps, code, what, at) in [
            (&self.snaps, "E0763", "snapped onto the open chain", span),
            (&self.lay_in, "E0764", into, mode_span),
        ] {
            let span = at;
            for s in steps {
                match s.status {
                    Status::Fail => out.push(
                        Diagnostic::error(
                            format!(
                                "link {} ({}) cannot be {what}: {}",
                                s.link,
                                name(s.member),
                                s.detail
                            ),
                            span,
                        )
                        .with_code(code),
                    ),
                    Status::Indeterminate => out.push(
                        Diagnostic::warning(
                            format!(
                                "link {} ({}) could not be shown to be {what}: {}",
                                s.link,
                                name(s.member),
                                s.detail
                            ),
                            span,
                        )
                        .with_code("W0750"),
                    ),
                    Status::Pass => {}
                }
            }
        }
        if let Some(t) = &self.thread {
            out.extend(thread_diagnostics(t, names, mode_span));
        }
        out
    }
}

/// A member's display name.
fn member_name(names: &[String], m: usize) -> String {
    names
        .get(m)
        .cloned()
        .unwrap_or_else(|| format!("part #{m}"))
}

/// The worst sampled extreme of a DOF report: the side nearer to (or beyond) its limit —
/// `(value, joint, phase)`.
fn worst_extreme(d: &crate::route::DofReport) -> (f64, usize, f64) {
    let (lo, hi) = d.limits;
    let up = hi - d.max.value;
    let down = if lo == f64::NEG_INFINITY {
        f64::INFINITY
    } else {
        d.min.value - lo
    };
    if up <= down {
        (d.max.value, d.max.index, d.max.phase)
    } else {
        (d.min.value, d.min.index, d.min.phase)
    }
}

/// The threading's one-line account (all clear).
fn thread_summary(t: &ThreadCheck, names: &[String]) -> String {
    let closest = t
        .pairs
        .iter()
        .min_by(|a, b| a.1.min_sampled.total_cmp(&b.1.min_sampled))
        .map(|(_, p)| {
            format!(
                "; closest {} mm: {} to {}",
                crate::joint::num(p.min_sampled),
                member_name(names, p.a),
                member_name(names, p.b)
            )
        })
        .unwrap_or_default();
    format!(
        "threaded in at the entry (s = {} mm; {} {} clear there) and pulled along the path \
         head first until the head is back at the entry, the tensioner held at its slack end \
         (t = {} mm): certified clear of the structure ({} pairs{closest}) with every joint \
         in range",
        crate::joint::num(t.entry),
        t.links.len(),
        if t.every_link {
            "links (every link: a wheel is not symmetric under one tooth)"
        } else {
            "links (the head-most of each kind)"
        },
        crate::joint::num(t.travel),
        t.pairs.len()
    )
}

/// The threading's problems (empty when it passes), for the summary.
fn thread_problems(t: &ThreadCheck, names: &[String]) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(why) = &t.unavailable {
        out.push(format!("its threading was not checked: {why}"));
        return out;
    }
    for (r, p) in &t.pairs {
        match p.status {
            Status::Fail => out.push(format!(
                "link {r}'s {} collides with {} while threaded along the path (joint 0 at phase \
                 {} mm)",
                member_name(names, p.a),
                member_name(names, p.b),
                crate::joint::num(p.phase)
            )),
            Status::Indeterminate => out.push(format!(
                "link {r}'s {} could not be certified clear of {} while threaded",
                member_name(names, p.a),
                member_name(names, p.b)
            )),
            Status::Pass => {}
        }
    }
    match &t.ranges {
        Some(Ok(rep)) => match rep.verdict() {
            crate::route::Verdict::Fail => {
                out.push("a joint leaves its range while threaded".into())
            }
            crate::route::Verdict::Indeterminate => {
                out.push("the joint ranges while threaded could not be certified".into())
            }
            crate::route::Verdict::Pass => {}
        },
        Some(Err(e)) => out.push(format!("the threading motion could not be checked: {e}")),
        None => {}
    }
    out
}

/// `E0765` / `E0766` / `W0750` of a threading.
fn thread_diagnostics(
    t: &ThreadCheck,
    names: &[String],
    span: crate::span::Span,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    if let Some(why) = &t.unavailable {
        out.push(
            Diagnostic::warning(
                format!("the chain's threading could not be checked: {why}"),
                span,
            )
            .with_code("W0750"),
        );
        return out;
    }
    for (r, p) in &t.pairs {
        match p.status {
            Status::Fail => out.push(
                Diagnostic::error(
                    format!(
                        "threaded along the path from the entry (s = {} mm, tensioner at {} mm), \
                         link {r}'s {} runs into {} (joint 0 at phase {} mm): the channel does \
                         not let the open chain through there — widen it, or thread from \
                         another entry",
                        crate::joint::num(t.entry),
                        crate::joint::num(t.travel),
                        member_name(names, p.a),
                        member_name(names, p.b),
                        crate::joint::num(p.phase)
                    ),
                    span,
                )
                .with_code("E0765"),
            ),
            Status::Indeterminate => out.push(
                Diagnostic::warning(
                    format!(
                        "threaded along the path, link {r}'s {} could not be certified clear of \
                         {} (closest sampled {} mm at phase {} mm)",
                        member_name(names, p.a),
                        member_name(names, p.b),
                        crate::joint::num(p.min_sampled),
                        crate::joint::num(p.phase)
                    ),
                    span,
                )
                .with_code("W0750"),
            ),
            Status::Pass => {}
        }
    }
    match &t.ranges {
        Some(Ok(rep)) => {
            for rr in &rep.ranges {
                for (meas, d) in &rr.measures {
                    let (v, joint, phase) = worst_extreme(d);
                    let deg = crate::joint::deg;
                    let range = crate::ride::limit_text(d.limits);
                    match d.verdict {
                        crate::route::Verdict::Fail => out.push(
                            Diagnostic::error(
                                format!(
                                    "threaded along the path (tensioner at {} mm), joint \
                                     {joint} reaches {} {}° at phase {} mm, outside its \
                                     operating range ({} {range}): the open chain bends more \
                                     than the joint allows there",
                                    crate::joint::num(t.travel),
                                    meas.name(),
                                    deg(v),
                                    crate::joint::num(phase),
                                    meas.name()
                                ),
                                span,
                            )
                            .with_code("E0766"),
                        ),
                        crate::route::Verdict::Indeterminate => out.push(
                            Diagnostic::warning(
                                format!(
                                    "threaded along the path, the {} of joint {joint} could \
                                     not be certified within its range ({range}): sampled \
                                     worst {}°",
                                    meas.name(),
                                    deg(v)
                                ),
                                span,
                            )
                            .with_code("W0750"),
                        ),
                        crate::route::Verdict::Pass => {}
                    }
                }
            }
            if rep.verdict() == crate::route::Verdict::Indeterminate
                && !out.iter().any(|d| d.code.as_deref() == Some("W0750"))
            {
                out.push(
                    Diagnostic::warning(
                        "the threading motion could not be certified (refinement capped)"
                            .to_string(),
                        span,
                    )
                    .with_code("W0750"),
                );
            }
        }
        Some(Err(e)) => out.push(
            Diagnostic::warning(
                format!("the threading motion could not be checked: {e}"),
                span,
            )
            .with_code("W0750"),
        ),
        None => {}
    }
    out
}

/// Every chain member (each ride's links in chain order, each followed by the parts it
/// carries) — the members the insertion-order search leaves to [`check`].
pub fn chain_members(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    let (_, parent) = crate::assembly::solve_walk(design, graph);
    let mut out = Vec::new();
    for s in crate::ride::setups(design, graph).into_iter().flatten() {
        let carriers = crate::ride_motion::carriers(graph, &parent, &s);
        for (k, &l) in s.links.iter().enumerate() {
            if l == 0 || out.contains(&l) {
                continue;
            }
            out.push(l);
            for (m, c) in carriers.iter().enumerate() {
                if *c == Carrier::Link(k) && m != l && m != 0 && !out.contains(&m) {
                    out.push(m);
                }
            }
        }
    }
    out
}

/// A body: its handle at the build pose and its box.
fn body(backend: &mut impl GeometryBackend, h: Handle) -> Option<(Handle, Option<BBox>)> {
    let b = backend
        .measure_bbox(h)
        .ok()
        .and_then(|b| crate::assembly_collision::trusted_box(&b));
    Some((h, b))
}

fn moved(
    backend: &mut impl GeometryBackend,
    h: Handle,
    t: &Transform,
) -> Option<(Handle, Option<BBox>)> {
    let m = crate::joint::apply_transform(backend, h, t).ok()?;
    body(backend, m)
}

/// The retraction of a sweep of `moving` along `d`: the extent of every box along it.
fn retraction(moving: &Option<BBox>, others: &[Option<BBox>], d: [f64; 3]) -> f64 {
    let proj = |b: &BBox| {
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
    let Some(m) = moving else {
        return 200.0;
    };
    let (lo, _) = proj(m);
    let far = others
        .iter()
        .flatten()
        .chain(std::iter::once(m))
        .map(|b| proj(b).1)
        .fold(f64::NEG_INFINITY, f64::max);
    (far - lo).max(0.0) + crate::insertion::RETRACTION_MARGIN_MM
}

/// Sweep each `moving` body along `d` against each static; the worst status.
pub(crate) fn sweep(
    backend: &mut impl GeometryBackend,
    moving: &[(Handle, Option<BBox>)],
    statics: &[(Handle, Option<BBox>)],
    d: [f64; 3],
) -> Status {
    let all: Vec<Option<BBox>> = moving.iter().chain(statics).map(|x| x.1).collect();
    let mut st = Status::Pass;
    for (mh, mb) in moving {
        let r = retraction(mb, &all, d);
        let samples = crate::insertion::sample_count(r);
        for (sh, sb) in statics {
            let s = crate::insertion::sweep_pair(
                backend,
                *mh,
                mb.as_ref(),
                d,
                r,
                samples,
                *sh,
                sb.as_ref(),
                false,
                crate::assembly_collision::PRESS_FIT_ALLOWANCE,
            );
            st = crate::joint::worst(st, s);
            if st == Status::Fail {
                return st;
            }
        }
    }
    st
}

/// Prove every ride's chain assembly (see the module docs), lowering nothing: `placements`
/// are the members' placed handles at the build pose ([`crate::geom::lower_with_placements`]).
pub fn check(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
) -> Vec<ChainAssembly> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    let (_, parent) = crate::assembly::solve_walk(design, graph);
    let mut out = Vec::new();
    for (r, s) in crate::ride::setups(design, graph).into_iter().enumerate() {
        let Ok(s) = s else { continue };
        let carriers = crate::ride_motion::carriers(graph, &parent, &s);
        out.push(check_one(
            design, graph, solved, placements, backend, r, &s, &carriers,
        ));
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn check_one(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &Placements,
    backend: &mut impl GeometryBackend,
    r: usize,
    s: &RideSetup,
    carriers: &[Carrier],
) -> ChainAssembly {
    let n = s.links.len();
    let nm = graph.parts.len();
    let mode = design
        .rides
        .get(r)
        .map(|x| x.assembly.clone())
        .unwrap_or(RideAssembly::LayIn);
    let unavailable = |why: String| ChainAssembly {
        ride: r,
        snaps: Vec::new(),
        mode: mode.clone(),
        lay_in: Vec::new(),
        thread: None,
        unavailable: Some(why),
    };
    // Each member's placed handle (build pose) and world placement.
    let mut handle = Vec::with_capacity(nm);
    for p in &graph.parts {
        handle.push(crate::geom::placement_of(placements, p.shape));
    }
    let place = |m: usize| solved.placement(m);
    // The members of each link's group (the link + the parts it carries).
    let group = |k: usize| -> Vec<usize> {
        (0..nm)
            .filter(|&m| m == s.links[k] || carriers[m] == Carrier::Link(k))
            .collect()
    };
    let resolver = design.manufacturing_resolver();
    let tol = |m: usize, spec: &crate::joint::JointSpec| {
        graph
            .parts
            .get(m)
            .and_then(|p| resolver.part(p.shape).fdm)
            .map(|x| crate::joint::size_tolerance(&x))
            .unwrap_or_else(|| crate::joint::size_tolerance(&spec.sizing))
    };
    // The STRAIGHT open layout: link 0 where it is built, every next link at its joint's
    // neutral pose: L_k = L_(k-1) ∘ F_prev ∘ F_next⁻¹ (member placements).
    let Some(p0) = place(s.links[0]) else {
        return unavailable("link 0 is not placed".into());
    };
    let mut layout = vec![p0];
    for k in 1..n {
        let rj = &s.joints[k];
        let lk = layout[k - 1]
            .compose(&rj.prev_member_frame)
            .compose(&rj.next_member_frame.inverse());
        layout.push(lk);
    }
    // W5c — the chain's LOCK collars ([`collars`]): every collar is PARKED on its socket
    // (pre-assembly) when its link joins the open chain, and LOCKED (slid up through its
    // certified detent, [`lock_step`]) right after its own joint's snap, before the next
    // link — the open chain is then handled locked while it is built and laid in. The
    // closing joint's collar stays parked through the lay-in and locks LAST, after the
    // closing snap.
    let collars = collars(design, graph, solved, s);
    let collar_of = |m: usize| collars.iter().find(|c| c.member == m);
    // The group of link k moved from the build pose to its layout pose, its collars
    // parked; plus each collar's LOCKED layout body (member → body).
    #[allow(clippy::type_complexity)]
    let at_layout = |backend: &mut _,
                     k: usize|
     -> Option<(
        Vec<(usize, Handle, Option<BBox>)>,
        Vec<(usize, Handle, Option<BBox>)>,
    )> {
        let pk = place(s.links[k])?;
        let delta = layout[k].compose(&pk.inverse());
        let mut v = Vec::new();
        let mut locked = Vec::new();
        for m in group(k) {
            let (h, b) = moved(backend, handle[m]?, &delta)?;
            match collar_of(m) {
                Some(c) => {
                    let p = delta.apply_dir(c.park);
                    let parked = moved(backend, h, &Transform::translation(p[0], p[1], p[2]))?;
                    v.push((m, parked.0, parked.1));
                    locked.push((m, h, b));
                }
                None => v.push((m, h, b)),
            }
        }
        Some((v, locked))
    };
    let mut locked_body: Vec<(usize, Handle, Option<BBox>)> = Vec::new();
    let mut snaps = Vec::new();
    let mut chain: Vec<(usize, Handle, Option<BBox>)> = Vec::new();
    let mark = backend.arena_mark();
    match at_layout(backend, 0) {
        Some((g, l)) => {
            chain.extend(g);
            locked_body.extend(l);
        }
        None => return unavailable("a chain part could not be placed in the kernel".into()),
    }
    for k in 1..n {
        let rj = &s.joints[k];
        let member = s.links[k];
        let step = |status: Status, detail: String| ChainStep {
            link: k,
            member,
            status,
            detail,
        };
        let Some(spec) = design.joints.get(rj.joint) else {
            snaps.push(step(
                Status::Indeterminate,
                "internal: no joint spec".into(),
            ));
            continue;
        };
        let Some((g, l)) = at_layout(backend, k) else {
            snaps.push(step(
                Status::Indeterminate,
                "the link could not be placed in the kernel".into(),
            ));
            continue;
        };
        locked_body.extend(l);
        if !spec.style.is_snap() {
            snaps.push(step(
                Status::Indeterminate,
                "a keyed joint's turn-and-push onto an open chain is not modelled (use snap \
                 joints for a ride's chain)"
                    .into(),
            ));
            chain.extend(g);
            continue;
        }
        // The receiver's joint frame (layout, world) and the snap direction.
        let (recv_world, recv_member, mover_member) = if rj.mover_next {
            (
                layout[k - 1].compose(&rj.prev_member_frame),
                s.links[k - 1],
                member,
            )
        } else {
            (
                layout[k].compose(&rj.next_member_frame),
                member,
                s.links[k - 1],
            )
        };
        let z = recv_world.z_axis();
        // The new link withdraws (is inserted from) along +Z if it is the mover, −Z if the
        // receiver.
        let d = if rj.mover_next {
            z
        } else {
            [-z[0], -z[1], -z[2]]
        };
        let deflection =
            crate::joint::snap_deflection(spec, tol(mover_member, spec), tol(recv_member, spec));
        let Some(region) = crate::joint::certified_region(spec, deflection, &recv_world, backend)
        else {
            snaps.push(step(
                Status::Indeterminate,
                "the snap's certified interference region could not be built".into(),
            ));
            chain.extend(g);
            continue;
        };
        // Carve the receiver: the previous link's member (on the chain) or the new link's.
        let mut moving: Vec<(Handle, Option<BBox>)> = Vec::new();
        let mut statics: Vec<(Handle, Option<BBox>)> = Vec::new();
        let mut carve_failed = false;
        for &(m, h, b) in &g {
            if m == recv_member {
                match backend.cut(h, region).ok().and_then(|c| body(backend, c)) {
                    Some(x) => moving.push(x),
                    None => carve_failed = true,
                }
            } else {
                moving.push((h, b));
            }
        }
        for &(m, h, b) in &chain {
            if m == recv_member {
                match backend.cut(h, region).ok().and_then(|c| body(backend, c)) {
                    Some(x) => statics.push(x),
                    None => carve_failed = true,
                }
            } else {
                statics.push((h, b));
            }
        }
        let st = if carve_failed {
            Status::Indeterminate
        } else {
            sweep(backend, &moving, &statics, d)
        };
        let detail = match st {
            Status::Pass => format!(
                "snaps onto link {} along its joint's axis, clear of the open chain",
                k - 1
            ),
            Status::Fail => format!(
                "its straight approach along joint {k}'s axis onto link {} collides with the open \
                 chain (in the straight layout, every joint at its neutral pose)",
                k - 1
            ),
            Status::Indeterminate => "the snap path could not be measured".into(),
        };
        snaps.push(step(st, detail));
        chain.extend(g);
        // W5c: lock this joint's collar now (slid up from its parked position).
        if let Some(c) = collars.iter().find(|c| c.joint == k) {
            let at = locked_body.iter().find(|x| x.0 == c.member).copied();
            let (st, detail) = match (at, design.joints.get(c.spec)) {
                (Some((_, lh, lb)), Some(spec)) => {
                    let st = lock_step(backend, spec, &recv_world, c, (lh, lb), &chain);
                    if let Some(e) = chain.iter_mut().find(|x| x.0 == c.member) {
                        *e = (c.member, lh, lb);
                    }
                    (st, lock_detail(st, c.travel, "the open chain"))
                }
                _ => (
                    Status::Indeterminate,
                    "its lock collar could not be placed in the kernel".to_string(),
                ),
            };
            snaps.push(ChainStep {
                link: k,
                member: c.member,
                status: st,
                detail,
            });
        }
    }
    let _ = backend.arena_truncate(mark);
    // The closing joint's collar (joint 0): parked through the lay-in, locked last — at the
    // build pose, after the closing snap, against everything.
    let closing = collars.iter().find(|c| c.joint == 0);
    let closing_step = |backend: &mut _| -> Option<ChainStep> {
        let c = closing?;
        let spec = design.joints.get(c.spec)?;
        let lh = handle[c.member]?;
        let lb = body(backend, lh)?.1;
        let all: Vec<(usize, Handle, Option<BBox>)> = (0..nm)
            .filter(|&m| m != c.member)
            .filter_map(|m| {
                let h = handle[m]?;
                let (h, b) = body(backend, h)?;
                Some((m, h, b))
            })
            .collect();
        let st = lock_step(backend, spec, &c.frame, c, (lh, lb), &all);
        Some(ChainStep {
            link: 0,
            member: c.member,
            status: st,
            detail: lock_detail(st, c.travel, "the closed chain and the structure"),
        })
    };
    // THREADED: each checked link put in at the entry, the open chain pulled along the path.
    if let RideAssembly::Thread {
        entry, direction, ..
    } = &mode
    {
        let tc = crate::ride_motion::check_threading(
            design, graph, solved, s, carriers, placements, *entry, *direction, backend,
        );
        let lay_in = tc
            .entries
            .iter()
            .map(|&(k, st)| ChainStep {
                link: k,
                member: s.links[k],
                status: st,
                detail: match st {
                    Status::Pass => "goes in at the entry, clear of the structure".into(),
                    Status::Fail => format!(
                        "put in at the entry (s = {} mm) {} it collides with the structure — \
                         the channel must be open there",
                        crate::joint::num(*entry),
                        if direction.is_some() {
                            "along the declared direction"
                        } else {
                            "along its up"
                        }
                    ),
                    Status::Indeterminate => "its way in at the entry could not be measured".into(),
                },
            })
            .collect();
        snaps.extend(closing_step(backend));
        return ChainAssembly {
            ride: r,
            snaps,
            mode,
            lay_in,
            thread: Some(tc),
            unavailable: None,
        };
    }
    // The lay-in: every link group at its final pose lowered along its up (or the declared
    // drop-in direction), against the structure (every non-chain member) at the build pose.
    let chain_set: Vec<usize> = (0..n).flat_map(group).collect();
    let mut statics: Vec<(Handle, Option<BBox>)> = Vec::new();
    for (m, h) in handle.iter().enumerate() {
        if chain_set.contains(&m) {
            continue;
        }
        if let Some(h) = *h {
            if let Some(x) = body(backend, h) {
                statics.push(x);
            }
        }
    }
    let mut lay_in = Vec::new();
    for k in 0..n {
        let member = s.links[k];
        let Some(pk) = place(member) else { continue };
        let up = match &mode {
            RideAssembly::DropIn { direction, .. } => match place(s.track_member) {
                Some(tw) => {
                    let w = tw.apply_dir(s.track_frame.apply_dir(*direction));
                    [-w[0], -w[1], -w[2]]
                }
                None => continue,
            },
            _ => pk.compose(&s.link_frames[k]).z_axis(),
        };
        let along = if matches!(mode, RideAssembly::DropIn { .. }) {
            "along the declared drop-in direction"
        } else {
            "along its up"
        };
        // (The closing joint's collar is still parked on its socket.)
        let moving: Vec<(Handle, Option<BBox>)> = group(k)
            .into_iter()
            .filter_map(|m| {
                let h = handle[m]?;
                match closing.filter(|c| c.member == m) {
                    Some(c) => moved(
                        backend,
                        h,
                        &Transform::translation(c.park[0], c.park[1], c.park[2]),
                    ),
                    None => body(backend, h),
                }
            })
            .collect();
        let st = sweep(backend, &moving, &statics, up);
        lay_in.push(ChainStep {
            link: k,
            member,
            status: st,
            detail: match st {
                Status::Pass => format!("drops into the track {along}, clear of the structure"),
                Status::Fail => format!(
                    "lowered {along} it collides with the structure (the track's channel / \
                     posts / wheels) on the way in{}",
                    if matches!(mode, RideAssembly::LayIn) {
                        " — an enclosed channel is threaded: `thread_from(entry)`"
                    } else {
                        ""
                    }
                ),
                Status::Indeterminate => "its drop-in path could not be measured".into(),
            },
        });
    }
    snaps.extend(closing_step(backend));
    ChainAssembly {
        ride: r,
        snaps,
        mode,
        lay_in,
        thread: None,
        unavailable: None,
    }
}

/// W5c — a ride joint's LOCK collar (see [`check_one`]).
struct Collar {
    /// The ride joint (joint `k` joins link `k-1` and link `k`; 0 closes the loop).
    joint: usize,
    /// The collar's member.
    member: usize,
    /// The joint's receiver member (its detent is carved for the slide).
    receiver: usize,
    /// Index into [`Design::joints`].
    spec: usize,
    /// The slide from parked to locked (mm).
    travel: f64,
    /// The parking displacement at the build pose (world): `−travel` along the joint axis.
    park: [f64; 3],
    /// The receiver's joint frame at the build pose (world).
    frame: Transform,
}

/// Every locked ride joint's collar (joined with `joint(sock, ball, lock)`).
fn collars(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    s: &RideSetup,
) -> Vec<Collar> {
    let mut out = Vec::new();
    for (k, rj) in s.joints.iter().enumerate() {
        let Some(conn) = design.connectors.get(rj.connector) else {
            continue;
        };
        let Some(lk) = design.joints.get(rj.joint).and_then(|j| j.lock()) else {
            continue;
        };
        // The collar's connector: the same builder, recorded by the same `joint(...)` call
        // (it shares the joint's receiver interface); its graph edge runs receiver → collar.
        let Some(edge) = design.connectors.iter().enumerate().find_map(|(li, c)| {
            (c.kind.lock() == Some(rj.joint) && c.a == conn.a)
                .then(|| graph.edges.iter().find(|e| e.connector == li))
                .flatten()
        }) else {
            continue;
        };
        let Some(frame) =
            crate::assembly::world_interface_frame(design, graph, solved, conn.a, edge.a)
        else {
            continue;
        };
        let z = frame.z_axis();
        let t = lk.dims.travel;
        out.push(Collar {
            joint: k,
            member: edge.b,
            receiver: edge.a,
            spec: rj.joint,
            travel: t,
            park: [-t * z[0], -t * z[1], -t * z[2]],
            frame,
        });
    }
    out
}

/// The LOCK STEP of a collar: from its locked body `locked` withdrawn DOWN its joint axis
/// by its travel (the reverse of sliding it up into the lock) against every body of
/// `others` but itself, the receiver's pawl bumps carved out (the CERTIFIED detent, the
/// only material the collar passes) — the same slide the insertion-order search checks.
fn lock_step(
    backend: &mut impl GeometryBackend,
    spec: &crate::joint::JointSpec,
    frame: &Transform,
    c: &Collar,
    locked: (Handle, Option<BBox>),
    others: &[(usize, Handle, Option<BBox>)],
) -> Status {
    let z = frame.z_axis();
    let d = [-z[0], -z[1], -z[2]];
    let samples = crate::insertion::sample_count(c.travel);
    let mut st = Status::Pass;
    for &(m, h, b) in others {
        if m == c.member {
            continue;
        }
        let (h, b) = if m == c.receiver {
            match crate::joint::carve_detent(spec, frame, h, backend).and_then(|x| body(backend, x))
            {
                Some(x) => x,
                None => return Status::Indeterminate,
            }
        } else {
            (h, b)
        };
        let s = crate::insertion::sweep_pair(
            backend,
            locked.0,
            locked.1.as_ref(),
            d,
            c.travel,
            samples,
            h,
            b.as_ref(),
            false,
            crate::assembly_collision::PRESS_FIT_ALLOWANCE,
        );
        st = crate::joint::worst(st, s);
        if st == Status::Fail {
            break;
        }
    }
    st
}

/// How a passing lock step's detail begins (the summary counts them).
const LOCK_STEP: &str = "locks its joint's collar";

/// The words of a lock step.
fn lock_detail(st: Status, travel: f64, against: &str) -> String {
    match st {
        Status::Pass => format!(
            "{LOCK_STEP} (slid up {} mm through its detent, clear of {against})",
            crate::joint::num(travel)
        ),
        Status::Fail => format!(
            "its joint's collar cannot slide up {} mm into its lock: the slide collides with              {against}",
            crate::joint::num(travel)
        ),
        Status::Indeterminate => "its collar's slide into the lock could not be measured".into(),
    }
}
