//! HELD closing members: a compression spring's release deferred to a later member.
//!
//! A spring closed by a straight axial compression ([`GeneralInstalled::axial_compression`])
//! pushes its closing member `b` away from its first seat `a` along the pose's `+Z`. In the
//! mounting order `b` goes in compressing the spring, and is then RELEASED: something must
//! take that push. Without holds the release happens at once, so `b` needs a fastened path
//! to `a` among the parts already in ([`Scene::secured`]). Often the part that takes the push
//! comes later: a yoke pressed against its coils is held by hand while the legs go in from
//! below, and only then rests on their shoulders. Here the release may wait for that part.
//!
//! The spring is RELEASED in a set of present parts when both seats are present and either
//! `b` has that fastened path to `a`, or every `slide` / `rail` of `b` runs along the push,
//! sits at its finished end stop against it, is measured engaged on its finished guide, and
//! goes to a part fastened to `a` — the slides / rails locking `b`'s spin (a keyed rail or
//! two round slides on distinct axis lines), and `b` measured bearing on one of those parts
//! in its end plane (the stop is material, not only a declared range end). Both conditions only grow with the present set, so in the mounting
//! order a spring stays released once it is: the HOLD runs from `b`'s insertion to the first
//! part whose insertion releases it, and the reverse (disassembly) search sees it begin at
//! that part's withdrawal. Whether a closing member is held is a function of the present set
//! alone, which keeps the search's memo of failed states exact.
//!
//! The hold is the closing member's, not a spring's. Springs that share a closing member and a
//! push share its end stops, but each has its own first seat, and a seat may be fastened to the
//! stops later than another (a loose stand that a clamp ties down last), and a printed leaf may
//! wait for the rail stop of the finished assembly: the member is let go only when the LAST of
//! its springs is released ([`mark_holds`]).
//!
//! Only a spring released in the FINISHED assembly may be held (else nothing ever takes the
//! push), at most [`MAX_HELD`] closing member is held at a time (one pair of hands), and a
//! printed coil's guide must be fastened to the first seat before the closing member compresses
//! the coil, exactly as without a hold (the hand holds the closing member, not the coil), so it
//! is in when the hold ends too.

use super::{Scene, SpringStep, AXIAL_EPS};
use crate::assembly::world_interface_frame;
use crate::diag::Diagnostic;
use crate::geom::GeometryBackend;
use crate::ir::ConnectorKind;
use std::collections::BTreeMap;

/// How many closing members may be held at once in the mounting order.
pub(crate) const MAX_HELD: usize = 1;

/// How far (mm) a slide / rail coordinate may lie from its range end for the end stop to
/// count as engaged in the finished pose.
const STOP_EPS: f64 = 1e-6;

/// How far apart (mm) two parallel round slides' axis lines must be to lock the closing
/// member's spin about them (the accepted geometry tolerance).
const SPIN_LOCK_MM: f64 = 1e-3;

/// Set [`SpringStep::held_until`] on the finished mounting `order`: a closing member is held
/// until the LAST of its springs is released, and every spring step of it says so — also one
/// released earlier or at once, whose own text would let the closing member go too soon. A
/// spring in `releases` (spring site → the member whose insertion releases it) is released
/// there. A leaf that opens onto its rail stop ([`SpringStep::release_at_stop`]) is released at
/// the end of the order, where that stop is proved; when it is the closing member's only
/// spring, its own step says that and nothing is marked.
pub(crate) fn mark_holds(
    steps: &mut [SpringStep],
    releases: &BTreeMap<usize, usize>,
    order: &[usize],
) {
    let released_at = |s: &SpringStep| {
        let shares = |o: &&SpringStep| o.closer == s.closer;
        if s.release_at_stop.is_some() && steps.iter().filter(shares).count() > 1 {
            return order.len().checked_sub(1);
        }
        let member = releases.get(&s.site)?;
        order.iter().position(|m| m == member)
    };
    // Closing member → where in the order its hold ends.
    let mut ends: BTreeMap<usize, usize> = BTreeMap::new();
    for s in steps.iter() {
        if let Some(at) = released_at(s) {
            let end = ends.entry(s.closer).or_insert(at);
            *end = at.max(*end);
        }
    }
    for s in steps {
        s.held_until = ends.get(&s.closer).and_then(|&at| order.get(at)).copied();
    }
}

impl Scene<'_> {
    /// Decide once, on the finished assembly (`full`), which general springs may be held and
    /// which end stops take their push ([`Self::released`]).
    pub(crate) fn enable_holds(&mut self, backend: &mut impl GeometryBackend, full: &[bool]) {
        // The stops depend on the closing member and the push alone: springs sharing both
        // (the coils under one yoke) share one measurement.
        let mut known = BTreeMap::new();
        let mut stops = Vec::with_capacity(self.general.len());
        for i in 0..self.general.len() {
            let s = &self.general[i];
            let key = (s.pose.members.b, s.pose.frame.z_axis().map(f64::to_bits));
            let found = match known.get(&key) {
                Some(found) => Clone::clone(found),
                None => {
                    let found = self.end_stops(backend, i);
                    known.insert(key, found.clone());
                    found
                }
            };
            stops.push(found);
        }
        self.stops = stops;
        self.holdable = (0..self.general.len())
            .map(|i| self.general[i].axial_compression() && self.released(full, i))
            .collect();
    }

    /// The `slide` / `rail` partners of general spring `i`'s closing member that take its
    /// push at their finished end stops: every slide / rail of the closing member runs along
    /// the push, sits at the end of its range that resists it and is measured engaged in the
    /// finished geometry (its guide in its bore, both ways along the axis); together they lock
    /// the closing member's spin (a keyed rail, or two round slides on distinct axis lines);
    /// and the closing member's end face along the push bears (measured) on at least one of
    /// those partners. `None` when any of that fails or it has none.
    fn end_stops(&self, backend: &mut impl GeometryBackend, i: usize) -> Option<Vec<usize>> {
        let s = self.general.get(i)?;
        if !s.axial_compression() {
            return None;
        }
        let b = s.pose.members.b;
        let push = s.pose.frame.z_axis();
        let component = push.iter().position(|v| (v.abs() - 1.0).abs() <= 1e-12)?;
        let direction = push[component];
        let same = |x: [f64; 3], y: [f64; 3]| {
            x.into_iter()
                .zip(y)
                .all(|(p, q)| (p - q).abs() <= AXIAL_EPS)
        };
        let values = crate::mechanism::joint_values(self.design, self.graph, self.solved);
        let bounds: Vec<_> = self.members.iter().map(|m| Some(m.bounds)).collect();
        let mut partners = Vec::new();
        // The axis lines of the round `slide`s (each leaves the spin about itself free) and
        // whether a keyed `rail` locks the spin.
        let mut slide_axes: Vec<[f64; 3]> = Vec::new();
        let mut keyed = false;
        for e in self.graph.edges.iter().filter(|e| e.a == b || e.b == b) {
            let other = if e.b == b { e.a } else { e.b };
            let conn = self.design.connectors.get(e.connector)?;
            let (joint, rail) = match conn.kind {
                ConnectorKind::Slide { joint } => (joint, false),
                ConnectorKind::Rail { joint } => (joint, true),
                _ => continue,
            };
            let frame = world_interface_frame(self.design, self.graph, self.solved, conn.a, e.a)?;
            // The coordinate grows as `e.b` moves along the frame's +Z relative to `e.a`.
            let coordinate = frame.z_axis().map(|x| if e.b == b { x } else { -x });
            let toward_upper = if same(push, coordinate) {
                true
            } else if same(push, coordinate.map(|x| -x)) {
                false
            } else {
                return None;
            };
            let (start, end) = self.design.mech_joints.get(joint)?.range?;
            let at = *values.get(joint)?.as_ref()?.first()?;
            let left = if toward_upper { end - at } else { at - start };
            if !(left.is_finite() && left.abs() <= STOP_EPS) {
                return None;
            }
            // The guide must really hold the closing member sideways: the FINISHED guide
            // inside its bore (a rail's tenon in its groove), with engagement left both ways
            // along the axis — a declared `slide` alone proves no lateral restraint.
            let (against, along) = crate::retention::finished_guide_engagement(
                self.design,
                self.graph,
                self.solved,
                backend,
                (&self.handles, &bounds),
                e.connector,
            )?;
            if !(against > AXIAL_EPS && along > AXIAL_EPS) {
                return None;
            }
            if rail {
                keyed = true;
            } else {
                slide_axes.push(frame.trans);
            }
            partners.push((other, frame.trans));
        }
        if partners.is_empty() {
            return None;
        }
        // Released onto its stops alone, the closing member must not turn either: a keyed
        // rail, or two round slides on distinct (parallel) axis lines.
        let apart = |p: [f64; 3], q: [f64; 3]| {
            let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
            let t = d[0] * push[0] + d[1] * push[1] + d[2] * push[2];
            let r = [d[0] - t * push[0], d[1] - t * push[1], d[2] - t * push[2]];
            r[0].hypot(r[1]).hypot(r[2]) > SPIN_LOCK_MM
        };
        let spin_locked = keyed
            || slide_axes
                .iter()
                .enumerate()
                .any(|(k, &p)| slide_axes[k + 1..].iter().any(|&q| apart(p, q)));
        if !spin_locked {
            return None;
        }
        let closer = self.members.get(b)?;
        let bounds = backend.measure_bbox_tight(closer.handle).ok()?;
        let (_, face) = super::axial_bounds(&bounds, component, direction)?;
        let bears = partners.iter().any(|&(other, origin)| {
            let Some(stop) = self.members.get(other) else {
                return false;
            };
            let mut point = origin;
            point[component] = direction * face;
            crate::spring_pose::seated_bearing(
                backend,
                closer.handle,
                stop.handle,
                point,
                push,
                push,
            )
            .is_ok_and(|area| area.is_some())
        });
        let mut partners: Vec<usize> = partners.into_iter().map(|(o, _)| o).collect();
        partners.sort_unstable();
        partners.dedup();
        bears.then_some(partners)
    }

    /// Whether general spring `i`'s closing member bears, MEASURED, on end stop `other` with
    /// its end face along the push (at a `slide` / `rail` between them): the bearing
    /// [`Self::end_stops`] asks of at least one partner, here of this one (the CARRY needs
    /// it of every guide that pushes the closing member home, [`super::carry`]).
    pub(crate) fn bears_on_stop(
        &self,
        backend: &mut impl GeometryBackend,
        i: usize,
        other: usize,
    ) -> bool {
        let Some(s) = self.general.get(i) else {
            return false;
        };
        let b = s.pose.members.b;
        let push = s.pose.frame.z_axis();
        let Some(component) = push.iter().position(|v| (v.abs() - 1.0).abs() <= 1e-12) else {
            return false;
        };
        let direction = push[component];
        let (Some(closer), Some(stop)) = (self.members.get(b), self.members.get(other)) else {
            return false;
        };
        let Ok(bounds) = backend.measure_bbox_tight(closer.handle) else {
            return false;
        };
        let Some((_, face)) = super::axial_bounds(&bounds, component, direction) else {
            return false;
        };
        for e in self
            .graph
            .edges
            .iter()
            .filter(|e| (e.a == b && e.b == other) || (e.b == b && e.a == other))
        {
            let Some(conn) = self.design.connectors.get(e.connector) else {
                continue;
            };
            if !matches!(
                conn.kind,
                ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }
            ) {
                continue;
            }
            let Some(frame) =
                world_interface_frame(self.design, self.graph, self.solved, conn.a, e.a)
            else {
                continue;
            };
            let mut point = frame.trans;
            point[component] = direction * face;
            if crate::spring_pose::seated_bearing(
                backend,
                closer.handle,
                stop.handle,
                point,
                push,
                push,
            )
            .is_ok_and(|area| area.is_some())
            {
                return true;
            }
        }
        false
    }

    /// Whether general spring `i` is installed and RELEASED in `present`: its closing member
    /// has a fastened path to its first seat, or every end stop that takes its push
    /// ([`Self::end_stops`]) is present and fastened to the first seat.
    pub(crate) fn released(&self, present: &[bool], i: usize) -> bool {
        let Some(s) = self.general.get(i) else {
            return false;
        };
        if !s.installed(present) {
            return false;
        }
        let (a, b) = (s.pose.members.a, s.pose.members.b);
        if self.secured(present, a, b) {
            return true;
        }
        let without = Self::without(present, b);
        self.stops
            .get(i)
            .and_then(Option::as_ref)
            .is_some_and(|stops| {
                stops
                    .iter()
                    .all(|&p| Self::present(present, p) && self.secured(&without, a, p))
            })
    }

    /// Whether general spring `i`'s closing member is HELD in `present`: it may be held, is
    /// installed, and is not released.
    pub(crate) fn held_spring(&self, present: &[bool], i: usize) -> bool {
        self.holdable.get(i).copied().unwrap_or(false)
            && self.general[i].installed(present)
            && !self.released(present, i)
    }

    /// The closing members held in `present` (distinct, ascending).
    pub(crate) fn held(&self, present: &[bool]) -> Vec<usize> {
        let mut held: Vec<usize> = (0..self.general.len())
            .filter(|&i| self.held_spring(present, i))
            .map(|i| self.general[i].pose.members.b)
            .collect();
        held.sort_unstable();
        held.dedup();
        held
    }

    /// Whether the withdrawal from `present` to `after` BEGINS a hold (in the mounting
    /// order: the withdrawn parts going in end it) — a spring released before and held
    /// after. The search tries such withdrawals last, so a hold spans few steps.
    pub(crate) fn begins_hold(&self, present: &[bool], after: &[bool]) -> bool {
        (0..self.general.len()).any(|i| {
            self.holdable.get(i).copied().unwrap_or(false)
                && self.general[i].installed(after)
                && self.released(present, i)
                && !self.released(after, i)
        })
    }

    /// The hold transition of a withdrawal from `present` to `after`: the spring sites the
    /// withdrawn parts release when they go in (in the mounting order the hold of their
    /// closing member ends there), or why the withdrawal is not allowed: a printed coil's
    /// guide that is not fastened to the first seat at that release, or more than
    /// [`MAX_HELD`] closing member held at once.
    pub(crate) fn hold_transition(
        &self,
        present: &[bool],
        after: &[bool],
    ) -> Result<Vec<usize>, Diagnostic> {
        let mut releases = Vec::new();
        for (i, s) in self.general.iter().enumerate() {
            if !(self.holdable.get(i).copied().unwrap_or(false)
                && s.installed(after)
                && self.released(present, i)
                && !self.released(after, i))
            {
                continue;
            }
            let (a, b) = (s.pose.members.a, s.pose.members.b);
            if let Some(guide) = s.coil_guide() {
                if guide != a
                    && !(Self::present(present, guide)
                        && self.secured(&Self::without(present, b), guide, a))
                {
                    return Err(s.pose.diagnostic(
                        self.design,
                        "printed coil guide must be fixed to the first seat when the held closing member is released",
                        "W0832",
                    ));
                }
            }
            releases.push(s.pose.site.0);
        }
        if !releases.is_empty() && self.held(after).len() > MAX_HELD {
            let first = self
                .general
                .iter()
                .find(|s| releases.contains(&s.pose.site.0));
            if let Some(s) = first {
                return Err(s.pose.diagnostic(
                    self.design,
                    format!("more than {MAX_HELD} closing member would have to be held at once"),
                    "W0832",
                ));
            }
        }
        Ok(releases)
    }

    /// The printed coils whose guide is a third part: `(spring index, first seat, closing
    /// member, guide)` for each, the guide neither seat. The search compresses such a coil
    /// only when its closing member goes in onto the first seat with the guide already
    /// fastened to that seat (`general.rs` `axial_path`, held or not) — the GUIDE-FIRST
    /// rule the search's guide conflict ([`crate::insertion`]) proves impossible when the
    /// closing member cannot go in past the guide.
    pub(crate) fn third_part_coil_guides(&self) -> Vec<(usize, usize, usize, usize)> {
        self.general
            .iter()
            .enumerate()
            .filter_map(|(i, s)| {
                let (a, b) = (s.pose.members.a, s.pose.members.b);
                let g = s.guide_first()?;
                (g != b).then_some((i, a, b, g))
            })
            .collect()
    }

    /// The site of a printed coil installed in `present` whose guide is the third part `m`
    /// (neither of its seats), if any: `m` must not leave before the coil's closing member
    /// (`insertion.rs` `withdraw`).
    pub(crate) fn installed_coil_guided_by(&self, present: &[bool], m: usize) -> Option<usize> {
        self.general
            .iter()
            .find(|s| s.guide_first() == Some(m) && s.pose.members.b != m && s.installed(present))
            .map(|s| s.pose.site.0)
    }

    /// The first seats of the springs that closing member `b` closes along a straight axial
    /// path (`general.rs` `axial_path`: coils, disc / wave stacks, rings), ascending. None of
    /// them can leave while `b` is present: `axial_path` refuses every member but the
    /// closing one ("the floor … must precede the closing member"), a spring seat joins no
    /// group, and a seat moved as an attached reference may not change a spring's state.
    pub(crate) fn axial_first_seats(&self, b: usize) -> Vec<usize> {
        let mut seats: Vec<usize> = self
            .general
            .iter()
            .filter(|s| s.pose.members.b == b && s.closes_axially())
            .map(|s| s.pose.members.a)
            .collect();
        seats.sort_unstable();
        seats.dedup();
        seats
    }

    /// General spring `i`'s diagnostic with `why` and `code`.
    pub(crate) fn general_diagnostic(&self, i: usize, why: String, code: &str) -> Diagnostic {
        self.general[i].pose.diagnostic(self.design, why, code)
    }

    /// General spring `i`'s site number (`spring #n` in the reports).
    pub(crate) fn general_site(&self, i: usize) -> usize {
        self.general[i].pose.site.0
    }

    /// The index of the general spring at `site`.
    pub(super) fn general_index(&self, site: crate::spring::SpringSiteId) -> Option<usize> {
        self.general.iter().position(|s| s.pose.site == site)
    }
}
