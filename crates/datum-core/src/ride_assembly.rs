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
//!  2. **Laid in** — every link, at its final (build-phase) pose, is lowered along its own
//!     `up` into the track: its sweep from above must clear the STRUCTURE (the track, the
//!     idler, the wheels, every other non-chain part; the chain moves as one body).
//!  3. **Closing snap** (kernel-free, at `datum check`, [`crate::ride::closing_check`]) — at
//!     the tensioner's slack end the loop is shorter than the chain by the SLACK; closing
//!     the last joint lifts its mover out by the joint's insertion stroke (lip top + ball
//!     radius): the slack must give at least that (`E0762`).

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle, Placements};
use crate::ir::Design;
use crate::ride::RideSetup;
use crate::ride_motion::Carrier;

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
    /// The lay-in of every link.
    pub lay_in: Vec<ChainStep>,
    /// Why the chain could not be checked at all, if so.
    pub unavailable: Option<String>,
}

impl ChainAssembly {
    /// The worst status over the steps (an unavailable check is Indeterminate).
    pub fn status(&self) -> Status {
        if self.unavailable.is_some() {
            return Status::Indeterminate;
        }
        self.snaps
            .iter()
            .chain(&self.lay_in)
            .map(|s| s.status)
            .fold(Status::Pass, crate::joint::worst)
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
        let bad: Vec<String> = self
            .snaps
            .iter()
            .chain(&self.lay_in)
            .filter(|s| s.status != Status::Pass)
            .map(|s| format!("{} {}", name(s.member), s.detail))
            .collect();
        if bad.is_empty() {
            format!(
                "ride #{}'s chain: snapped together open one joint at a time ({} snaps, each \
                 clear), laid into the track along each link's up ({} links clear), closed by \
                 one snap at the tensioner's slack end",
                self.ride,
                self.snaps.len(),
                self.lay_in.len()
            )
        } else {
            format!(
                "ride #{}'s chain cannot be assembled: {}",
                self.ride,
                bad.join("; ")
            )
        }
    }

    /// `E0763` (a snap blocked) / `E0764` (a lay-in blocked) / `W0750` (not measured).
    pub fn diagnostics(&self, design: &Design, names: &[String]) -> Vec<Diagnostic> {
        let span = design
            .rides
            .get(self.ride)
            .map(|r| r.span)
            .unwrap_or(crate::span::Span::new(0, 0));
        let name = |m: usize| {
            names
                .get(m)
                .cloned()
                .unwrap_or_else(|| format!("part #{m}"))
        };
        let mut out = Vec::new();
        for (steps, code, what) in [
            (&self.snaps, "E0763", "snapped onto the open chain"),
            (&self.lay_in, "E0764", "laid into the track"),
        ] {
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
        out
    }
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
fn sweep(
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
    let unavailable = |why: String| ChainAssembly {
        ride: r,
        snaps: Vec::new(),
        lay_in: Vec::new(),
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
    // The group of link k moved from the build pose to its layout pose.
    let at_layout = |backend: &mut _, k: usize| -> Option<Vec<(usize, Handle, Option<BBox>)>> {
        let pk = place(s.links[k])?;
        let delta = layout[k].compose(&pk.inverse());
        let mut v = Vec::new();
        for m in group(k) {
            let (h, b) = moved(backend, handle[m]?, &delta)?;
            v.push((m, h, b));
        }
        Some(v)
    };
    let mut snaps = Vec::new();
    let mut chain: Vec<(usize, Handle, Option<BBox>)> = Vec::new();
    let mark = backend.arena_mark();
    match at_layout(backend, 0) {
        Some(g) => chain.extend(g),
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
        let Some(g) = at_layout(backend, k) else {
            snaps.push(step(
                Status::Indeterminate,
                "the link could not be placed in the kernel".into(),
            ));
            continue;
        };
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
    }
    let _ = backend.arena_truncate(mark);
    // The lay-in: every link group at its final pose lowered along its up, against the
    // structure (every non-chain member) at the build pose.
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
        let up = pk.compose(&s.link_frames[k]).z_axis();
        let moving: Vec<(Handle, Option<BBox>)> = group(k)
            .into_iter()
            .filter_map(|m| handle[m].and_then(|h| body(backend, h)))
            .collect();
        let st = sweep(backend, &moving, &statics, up);
        lay_in.push(ChainStep {
            link: k,
            member,
            status: st,
            detail: match st {
                Status::Pass => "drops into the track along its up, clear of the structure".into(),
                Status::Fail => {
                    "lowered along its up it collides with the structure (the track's channel / \
                     posts / wheels) on the way in"
                        .into()
                }
                Status::Indeterminate => "its drop-in path could not be measured".into(),
            },
        });
    }
    ChainAssembly {
        ride: r,
        snaps,
        lay_in,
        unavailable: None,
    }
}
