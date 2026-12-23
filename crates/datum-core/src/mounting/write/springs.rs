//! The lines of what springs: living hinges, carries and the springs themselves.

use std::collections::BTreeSet;

use super::super::moves::{scale, Come, Item, Move, Place, Step};
use super::super::{also, and_list, direction_words, fmt, group_name};
use super::Writer;
use crate::insertion::Carry;
use crate::ir::ConnectorKind;
use crate::part_plan::HingePrint;
use crate::spring_mount::{MountAction, SpringStep};

impl Writer<'_> {
    /// The living hinges' prints, each one part with its two halves, and what is bonded to them.
    pub(super) fn hinge_prints(&self, hinges: &[HingePrint]) -> Vec<Step> {
        let mut steps = Vec::new();
        let mut placed = BTreeSet::new();
        for &member in &self.order.order {
            if placed.contains(&member) {
                continue;
            }
            let group = hinges
                .iter()
                .find(|h| [h.members.a, h.members.b].contains(&member));
            let (members, what, angle) = if let Some(group) = group {
                let (a, b) = (self.name(group.members.a), self.name(group.members.b));
                let poses = &self.motions.springs.general;
                let q = poses.iter().find(|p| p.site == group.site);
                (
                    vec![group.members.a, group.members.b],
                    format!("the single relaxed print containing `{a}` and `{b}`"),
                    q.map(|p| p.length).filter(|q| q.abs() > 1e-8),
                )
            } else {
                (vec![member], format!("`{}`", self.name(member)), None)
            };
            let mut items: Vec<Item> = members.iter().map(|&m| Item::Member(m)).collect();
            items.extend(group.map(|g| Item::Spring(g.site.0)));
            let bend = angle.map(|q| {
                format!(
                    "Bend the living hinge to {}° in free space and hold it at that pose.",
                    fmt(q.to_degrees())
                )
            });
            let mut mates = Vec::new();
            for e in &self.graph.edges {
                if self.kind(e.connector) != Some(ConnectorKind::Glued) {
                    continue;
                }
                if members.contains(&e.a) && placed.contains(&e.b) {
                    mates.push(e.b);
                }
                if members.contains(&e.b) && placed.contains(&e.a) {
                    mates.push(e.a);
                }
            }
            let onto = mates.first().copied();
            // Its other half and the web are of a piece with the first.
            let brings = items.iter().enumerate().map(|(i, &item)| match i {
                0 => Come::onto(item, onto),
                _ => Come {
                    fixed: true,
                    bench: Some(Item::Member(members[0])),
                    ..Come::onto(item, Some(members[0]))
                },
            });
            let brings: Vec<Come> = brings.collect();
            let axis = self.order.withdrawals.get(member).copied().flatten();
            if let Some(axis) = axis {
                let direction = direction_words(axis.map(|x| -x));
                let mut mates: Vec<String> = mates.into_iter().map(|m| self.name(m)).collect();
                mates.sort();
                mates.dedup();
                let mates = mates
                    .into_iter()
                    .map(|m| format!("`{m}`"))
                    .collect::<Vec<_>>()
                    .join(", ");
                let coming = vec![vec![Move::coming(items, axis, [0.0; 3])]];
                if let Some(bend) = bend {
                    steps.push(Step {
                        place: Place::Bench,
                        brings,
                        ..Step::said(format!("Set out {what}. {bend}"))
                    });
                    steps.push(Step {
                        stages: coming,
                        ..Step::said(format!("Insert the held print {direction}, then bond it to {mates} and let the adhesive cure."))
                    });
                } else {
                    steps.push(Step {
                        brings,
                        stages: coming,
                        ..Step::said(format!("Insert {what} {direction}, then bond it to {mates} and let the adhesive cure."))
                    });
                }
            } else {
                steps.push(Step {
                    brings,
                    ..Step::said(format!("Place {what} (the base)."))
                });
                steps.extend(bend.map(|bend| Step::about(bend, items)));
            }
            placed.extend(members);
        }
        steps
    }

    /// The closing member of a carry, or one of its guides, going in on its own.
    pub(super) fn carried(&mut self, at: usize, m: usize, c: &Carry) -> Step {
        let out = self.order.withdrawals.get(m).copied().flatten();
        let d = out
            .map(|w| direction_words(w.map(|x| -x)))
            .unwrap_or_default();
        let who = format!("`{}`", self.name(m));
        let mut step = Step::said(if m == c.closer {
            self.carry_closer_line(c, &who, &d)
        } else {
            self.carry_guide_line(c, &who, &d, &[m])
        });
        let onto = self
            .joins(m)
            .find(|&(_, o)| self.place(o).is_some_and(|p| p < at));
        step.brings = vec![Come::onto(Item::Member(m), onto.map(|(_, o)| o))];
        let out = out.unwrap_or([0.0, 0.0, 1.0]);
        step.stages = vec![vec![Move::coming(
            vec![Item::Member(m)],
            out,
            scale(out, c.stroke),
        )]];
        if m == c.closer {
            self.with_relaxed_springs(&mut step, c);
        }
        if carrier_groups(c).last().and_then(|g| g.last()) == Some(&m) {
            self.carry_home(c, &d, at, &mut step);
        }
        step
    }

    /// The springs of a carry's closing member, set on their seats before it comes.
    pub(super) fn with_relaxed_springs(&self, step: &mut Step, c: &Carry) {
        let springs = self.order.spring_steps.iter();
        let springs: Vec<&SpringStep> = springs.filter(|s| s.closer == c.closer).collect();
        step.brings.extend(springs.iter().map(|s| spring_comes(s)));
        if !springs.is_empty() {
            let moves = springs.iter().map(|s| spring_goes_in(s)).collect();
            step.stages.insert(0, moves);
        }
    }

    /// The line bringing a carry's closing member (`what`: the closer or its pre-assembled
    /// group) in, moving `d`, one stroke short of its place with its coils relaxed under it.
    pub(super) fn carry_closer_line(&self, c: &Carry, what: &str, d: &str) -> String {
        let relaxed: Vec<String> = self
            .order
            .spring_steps
            .iter()
            .filter(|s| s.closer == c.closer)
            .map(|s| format!("#{} on `{}`", s.site, self.name(s.seat)))
            .collect();
        let between = if what == format!("`{}`", self.name(c.closer)) {
            "it".to_string()
        } else {
            format!("`{}`", self.name(c.closer))
        };
        let mut line = format!(
            "Bring {what} in, moving {d}, to {} mm short of its place, with the spring(s) {} \
             standing relaxed between {between} and their seats, and hold it there: its guides carry \
             it home.",
            fmt(c.stroke),
            and_list(&relaxed)
        );
        if c.center_coils {
            line.push_str(&format!(
                " Keep each coil centered on its guide axis within {} mm radially while threading and pressing the guides home.",
                fmt(crate::spring_mount::CARRY_CENTERING_MM)
            ));
        }
        line
    }

    /// A GUIDE's insertion line of a carry: the guide (or the carrier group it is pre-assembled
    /// in, [`Carry::carrier_groups`]) pushed in through the closing member and the relaxed coils
    /// of the `members` that guide one, until its stops meet the closer.
    pub(super) fn carry_guide_line(
        &self,
        c: &Carry,
        what: &str,
        d: &str,
        members: &[usize],
    ) -> String {
        let closer = self.name(c.closer);
        let sites: Vec<String> = c
            .threads
            .iter()
            .filter(|&&(g, _)| members.contains(&g))
            .map(|&(_, site)| format!("spring #{site}"))
            .collect();
        let stops = if sites.len() > 1 {
            "its stops meet"
        } else {
            "its stop meets"
        };
        format!(
            "Push {what} in, moving {d}, through `{closer}` and {} until {stops} `{closer}`.",
            and_list(&sites)
        )
    }

    /// The HOME STROKE of a carry, appended to the line of the LAST part of its unit: the
    /// closing member and its carrier groups pushed home together, what the guides are
    /// fastened to on the way, and how long the hold lasts (with the release line it needs).
    pub(super) fn carry_home(&mut self, c: &Carry, d: &str, at: usize, step: &mut Step) {
        let order = self.order;
        let stroke = fmt(c.stroke);
        let closer = self.name(c.closer);
        let springs: Vec<&SpringStep> = order
            .spring_steps
            .iter()
            .filter(|s| s.closer == c.closer)
            .collect();
        let groups = carrier_groups(c);
        let name = |x: usize| self.name(x);
        let unit: Vec<String> = std::iter::once(format!("`{closer}`"))
            .chain(groups.iter().map(|g| group_name(g, &name)))
            .collect();
        let force = springs.iter().map(|s| s.peak_force).fold(0.0, f64::max);
        let mut text = format!(
            " Then push {} together {stroke} mm further, moving {d}, into place: the spring(s) \
             compress by {stroke} mm, up to {} N each.",
            and_list(&unit),
            fmt(force)
        );
        // The closer's own group, and where it begins.
        let own = self.group(c.closer);
        let own = own.and_then(|g| order.subassemblies.get(g));
        let own = own.map_or(vec![c.closer], |sub| sub.members.clone());
        let start = own.first().and_then(|&m| self.place(m)).unwrap_or(at);
        for &g in groups.iter().flatten() {
            for (c_, other) in self.joins(g) {
                if other == c.closer || groups.iter().flatten().any(|&x| x == other) {
                    continue;
                }
                let own_line = order.hardware.iter().any(|h| h.connector == c_);
                if !own_line && self.place(other).is_some_and(|p| p < start) {
                    let more = also(self.design, self.graph, c_, g, other, &name);
                    text.push_str(&format!(" {more}."));
                }
            }
        }
        let release = springs
            .iter()
            .find_map(|s| s.held_until)
            .and_then(|y| Some((y, self.entry(self.place(y)?))));
        match release {
            Some((y, (at, until))) => {
                text.push_str(&format!(
                    " HOLD them there until `{}` is in (step \u{0}{until}\u{0}).",
                    self.name(y)
                ));
                self.releases.push((at, self.release(c.closer, y)));
            }
            None => text.push_str(
                " Hold them there until they are secured (allow any adhesive joint \
                 carrying the push to cure).",
            ),
        }
        step.text.push_str(&text);
        // All of them the last stroke.
        let out = own.first().and_then(|&m| {
            let axis = order.withdrawals.get(m).copied().flatten();
            axis.or_else(|| Some(order.subassemblies.get(self.group(m)?)?.axis))
        });
        let together = std::iter::once(&own).chain(&groups);
        let items = together.flat_map(|unit| self.motions.group(unit)).collect();
        let held = scale(out.unwrap_or([0.0, 0.0, 1.0]), c.stroke);
        step.stages.push(vec![Move::home(items, held)]);
    }

    /// The step that ends the hold of closing member `closer`: `last` is the last part to come in of
    /// all that take the push of its springs — its end stops, or what fastens it, them or a spring's
    /// first seat ([`SpringStep::held_until`]). A closing member short of its rail stop opens onto it
    /// then ([`SpringStep::release_at_stop`]).
    fn release(&self, closer: usize, last: usize) -> Step {
        let springs = self.order.spring_steps.iter();
        let opening = springs
            .filter(|s| s.closer == closer)
            .filter_map(|s| s.release_at_stop)
            .fold(0.0, f64::max);
        let mut text = format!(
            "Release the hold on `{}`: with `{}` in, everything that takes the push of its spring(s) is in place (allow any adhesive joint carrying the push to cure first).",
            self.name(closer),
            self.name(last)
        );
        if opening > 0.0 {
            text.push_str(&format!(
                " It opens {} mm onto its verified stop.",
                fmt(opening)
            ));
        }
        Step::about(text, vec![Item::Member(closer)])
    }

    /// Closing member `m` brought in moving `d` until it has compressed its coil: the words into
    /// `parts`, the guides it goes onto on the way out of `now`.
    pub(super) fn against_coil(
        &self,
        m: usize,
        s: &SpringStep,
        d: &str,
        now: &mut Vec<(usize, usize)>,
        parts: &mut Vec<String>,
    ) {
        let hold = if s.release_at_stop.is_some() {
            "Maintain that hold through the remaining assembly steps.".to_owned()
        } else {
            format!("Maintain that hold while securing `{}`.", self.name(m))
        };
        let mut during = Vec::new();
        for &(connector, entry) in &s.guide_entries {
            if let Some(i) = now.iter().position(|&(c, _)| c == connector) {
                let (c, other) = now.remove(i);
                let text = self.action(c, m, other);
                if entry >= s.stroke {
                    parts.push(format!("{text}, moving {d}."));
                } else {
                    during.push(format!("{text} as the spring compresses."));
                }
            }
        }
        parts.push(if parts.is_empty() {
            format!(
                "Bring `{}` in {d} until it contacts spring #{}.",
                self.name(m),
                s.site
            )
        } else {
            format!(
                "Continue {d} until `{}` contacts spring #{}.",
                self.name(m),
                s.site
            )
        });
        let compression = if during.is_empty() {
            "Compress the spring by"
        } else {
            parts.extend(during);
            "Continue to a total spring compression of"
        };
        parts.push(format!(
            "{compression} {} mm with ≈ {} N at full compression. {hold}",
            fmt(s.stroke),
            fmt(s.peak_force)
        ));
    }

    /// The lines of the springs that are not in a carry's: `(place, 0 before the lines there or
    /// 2 after them, the step)`.
    pub(super) fn spring_lines(&self) -> Vec<(usize, u8, Step)> {
        let order = self.order;
        let mut out: Vec<(usize, u8, Step)> = Vec::new();
        // The held closing members whose release is written: one per member, at the end of its hold
        // (`SpringStep::held_until`, the same on all its spring steps).
        let mut released = BTreeSet::new();
        let mut leaf_closures = BTreeSet::new();
        for spring in &order.spring_steps {
            let Some(at) = self.place(spring.closer) else {
                continue;
            };
            // A carried closing member's springs are in its carry's lines.
            if order.carries.iter().any(|c| c.closer == spring.closer) {
                continue;
            }
            let after = |text: String| Step::about(text, vec![Item::Member(spring.closer)]);
            let direction = direction_words(spring.approach);
            let stroke = fmt(spring.stroke);
            let force = fmt(spring.peak_force);
            let seat = self.name(spring.seat);
            let closer = self.name(spring.closer);
            let site = spring.site;
            // A HELD closing member: the release waits for the last part that takes the push, and for
            // any adhesive joint that carries it to cure.
            let held = spring.held_until;
            let held = held.and_then(|y| Some((y, self.entry(self.place(y)?))));
            if let Some((y, (at, _))) = held {
                if released.insert(spring.closer) {
                    out.push((at, 2, self.release(spring.closer, y)));
                }
            }
            let hold = held.map(|(y, (_, until))| {
                format!(
                    "HOLD `{closer}` there until `{}` is in (step \u{0}{until}\u{0})",
                    self.name(y)
                )
            });
            let text = match spring.action {
                MountAction::CompressCoil => {
                    if hold.is_some() {
                        // (Held together with the closing member's other springs: one release.)
                    } else if let Some(travel) = spring.release_at_stop {
                        out.push((order.order.len(), 2, after(format!(
                            "After the fixed joints have cured, release the preload hold on spring #{site} onto the verified rail end stop ({} mm opening travel).",
                            fmt(travel)
                        ))));
                    } else {
                        out.push((at, 2, after(format!(
                            "Release the preload hold on spring #{site} after `{closer}` is secured (allow any adhesive joint carrying preload to cure)."
                        ))));
                    }
                    let [x, y, z] = spring.seat_origin.map(fmt);
                    let shared = hold.map(|hold| format!(" {hold}.")).unwrap_or_default();
                    format!(
                        "Seat the relaxed spring #{site} on `{seat}` at ({x}, {y}, {z}) mm, moving {direction}. Hold it on the seat until `{closer}` makes contact.{shared}"
                    )
                }
                MountAction::FlexLeaf => {
                    if !leaf_closures.insert(spring.closer) {
                        continue;
                    }
                    let hold = if let Some(hold) = hold {
                        format!("{hold}.")
                    } else if let Some(travel) = spring.release_at_stop {
                        out.push((order.order.len(), 2, after(format!(
                            "After the keeper is secured, release the preload on `{closer}` onto the verified stop ({} mm opening travel).",
                            fmt(travel)
                        ))));
                        "Hold until the rail keeper is secured.".to_owned()
                    } else {
                        out.push((at, 2, after(format!(
                            "Release the preload on `{closer}` after it is secured and any adhesive carrying preload has cured."
                        ))));
                        "Hold until the pad is secured.".to_owned()
                    };
                    let preloads = order
                        .spring_steps
                        .iter()
                        .filter(|s| s.closer == spring.closer && s.action == MountAction::FlexLeaf)
                        .map(|s| {
                            format!(
                                "the integral leaf #{} on `{}` by {} mm with {} N",
                                s.site,
                                self.name(s.seat),
                                fmt(s.stroke),
                                fmt(s.peak_force),
                            )
                        })
                        .collect::<Vec<_>>()
                        .join(" and ");
                    format!("Bring `{closer}` in {direction} to preload {preloads}. {hold}")
                }
                MountAction::CompressPrintedCoil
                | MountAction::CompressDisc
                | MountAction::CompressWave => format!(
                    "Seat spring #{site} on `{seat}`, moving {direction}. During installation of `{closer}`, compress it {stroke} mm with up to {force} N and {}.",
                    hold.as_deref().unwrap_or("hold until the closure is secured")
                ),
                MountAction::SqueezeRing => format!(
                    "Stretch O-ring #{site} onto the inner wall of the groove in `{seat}`, moving {direction}. Install `{closer}` axially and squeeze the ring by {stroke} mm."
                ),
                MountAction::HookOn => format!(
                    "Stretch spring #{site} by {stroke} mm with up to {force} N. Slide both hooks onto the pins, moving {direction}, and fit keeper `{closer}` before releasing the hold."
                ),
                MountAction::WindLegs => {
                    let entry = format!(
                        "Slide relaxed spring #{site} onto the axle, moving {direction}, and hold leg A in its slot in `{seat}`."
                    );
                    let winding = if let Some(angle) = spring.hub_entry_angle {
                        let entry_angle = fmt(angle.to_degrees());
                        let take_up = fmt((spring.stroke + angle).to_degrees());
                        let close = fmt(-angle.to_degrees());
                        format!(
                            "Slide `{closer}` on at {entry_angle}° from its final angle. Wind leg B by {take_up}° into its slot and turn the hub by {close}° to its final position. Use about {force} N·mm at peak wind."
                        )
                    } else {
                        let degrees = fmt(spring.stroke.to_degrees());
                        format!(
                            "Wind leg B by {degrees}° with about {force} N·mm. Slide `{closer}` axially onto leg B."
                        )
                    };
                    format!("{entry} {winding} Maintain the hold until the retainers are in place.")
                }
            };
            let step = match spring.action {
                // It is of a piece with its seat, and came with it.
                MountAction::FlexLeaf => Step::about(text, vec![Item::Member(spring.seat)]),
                _ => Step {
                    place: match self.group(spring.closer) {
                        Some(g) if self.group(spring.seat) == Some(g) => Place::Bench,
                        _ => Place::Machine,
                    },
                    brings: vec![spring_comes(spring)],
                    stages: vec![vec![spring_goes_in(spring)]],
                    ..Step::said(text)
                },
            };
            out.push((at, 0, step));
        }
        out
    }
}

/// A carry's CARRIER GROUPS ([`Carry::carrier_groups`]), each in its pre-assembly order: a record
/// from before carrier groups existed carries none, and then every guide goes in on its own (a
/// group of one).
pub(super) fn carrier_groups(c: &Carry) -> Vec<Vec<usize>> {
    if c.carrier_groups.is_empty() {
        c.carriers.iter().map(|&g| vec![g]).collect()
    } else {
        c.carrier_groups.clone()
    }
}

pub(super) fn spring_comes(s: &SpringStep) -> Come {
    Come::onto(Item::Spring(s.site), Some(s.seat))
}

/// A spring goes onto its first seat as long as it is when all is mounted: how it is compressed,
/// stretched or wound is in the words.
pub(super) fn spring_goes_in(s: &SpringStep) -> Move {
    Move::coming(vec![Item::Spring(s.site)], s.approach.map(|x| -x), [0.0; 3])
}
