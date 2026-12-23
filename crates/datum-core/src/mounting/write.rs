//! Writes the steps of a verified order: every sentence with the motion it is about, from the
//! same part of the order ([`super::moves`]).

use std::collections::BTreeSet;

use super::moves::{scale, Come, Item, Motions, Move, Place, Step};
use super::{
    action, also, and_list, direction_words, fmt, group_name, offset_words, range_words, rank,
    rigid_path_line,
};
use crate::assembly::{world_interface_frame, AssemblyGraph, SolveResult};
use crate::insertion::{Carry, HardwareKind, InsertionOrder, Subassembly};
use crate::ir::{ConnectorKind, Design};
use crate::part_plan::HingePrint;
use crate::spring_mount::{MountAction, SpringStep};

/// What a line of the mounting instructions is, for its place and its step number.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LineKind {
    /// A part's own line.
    Part,
    /// A pre-assembled group going in as one unit.
    Group,
    /// Bolts or a panel nut ([`Fastening`]).
    Hardware {
        number: usize,
        displaced: usize,
        bench: bool,
    },
    /// The undoing of a maneuver (its number).
    Undo(usize),
    /// A ride's open chain going into its track.
    Chain,
    /// Its last joint closed, and the chain then run on to its place.
    Closing,
    Running,
}

/// One line on its way into the instructions. In its text a step is referred to as `\0n\0`: a
/// part's own line by its place `p` in the order, the insertion of a pre-assembled group by
/// `r + 1 + p` (`r` parts besides the base, `p` its last member's place), hardware by its number.
struct Line {
    /// The place in the order it stands at.
    at: usize,
    kind: LineKind,
    step: Step,
}

/// One line of hardware: a panel nut, or bolts that go in together
/// ([`crate::insertion::HardwareStep::joins`]).
struct Fastening {
    connectors: Vec<usize>,
    /// The assembly position of the last member in before it.
    at: usize,
    /// What a reference to its step carries.
    number: usize,
    displaced: usize,
    bench: bool,
    /// A panel nut that waits behind its panel for the part it is threaded onto.
    before_its_part: bool,
    step: Step,
}

impl Fastening {
    fn line(&self) -> Line {
        Line {
            at: self.at,
            kind: LineKind::Hardware {
                number: self.number,
                displaced: self.displaced,
                bench: self.bench,
            },
            step: self.step.clone(),
        }
    }
}

impl Step {
    fn said(text: String) -> Self {
        Step {
            text,
            ..Step::default()
        }
    }

    /// Something done to `items` that moves none of them.
    fn about(text: String, items: Vec<Item>) -> Self {
        Step {
            stages: vec![vec![Move::still(items)]],
            ..Self::said(text)
        }
    }
}

impl Come {
    fn onto(item: Item, onto: Option<usize>) -> Self {
        Come {
            item,
            onto: onto.map(Item::Member),
            fixed: false,
        }
    }
}

pub(super) struct Writer<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    solved: &'a SolveResult,
    order: &'a InsertionOrder,
    motions: Motions<'a>,
    /// What every member is called. A named part shows its name beside its member name
    /// (LANGUAGE.md §7.5).
    names: Vec<String>,
    /// Every member's place in the order.
    position: Vec<Option<usize>>,
    /// The pre-assembled group ([`InsertionOrder::subassemblies`]) every member is in.
    group_of: Vec<Option<usize>>,
    /// The members of the rides' chains, which go in as chains.
    chained: Vec<usize>,
    fastening: Vec<Fastening>,
    lines: Vec<Line>,
    /// The release lines of the carries' holds, by the place they stand at.
    releases: Vec<(usize, Step)>,
}

impl<'a> Writer<'a> {
    pub(super) fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        solved: &'a SolveResult,
        order: &'a InsertionOrder,
    ) -> Self {
        let names = crate::assembly::member_display_names(design, graph);
        let names = graph.parts.iter().zip(names);
        let names = names.map(|(p, n)| crate::assembly::labelled(design, p.shape, &n));
        let position: Vec<Option<usize>> = (0..graph.parts.len())
            .map(|m| order.order.iter().position(|&x| x == m))
            .collect();
        let mut group_of: Vec<Option<usize>> = vec![None; graph.parts.len()];
        for (g, sub) in order.subassemblies.iter().enumerate() {
            for &m in &sub.members {
                if let Some(x) = group_of.get_mut(m) {
                    *x = Some(g);
                }
            }
        }
        let chained = match order.chain_ways.is_empty() {
            true => Vec::new(),
            false => crate::ride_assembly::chain_members(design, graph),
        };
        Writer {
            design,
            graph,
            solved,
            order,
            motions: Motions {
                design,
                graph,
                solved,
                order,
                position: position.clone(),
                springs: crate::spring_pose::resolve_poses(design, graph, solved),
            },
            names: names.collect(),
            position,
            group_of,
            chained,
            fastening: Vec::new(),
            lines: Vec::new(),
            releases: Vec::new(),
        }
    }

    pub(super) fn write(mut self) -> Vec<Step> {
        let Some(&ground) = self.order.order.first() else {
            return Vec::new();
        };
        let hinges = crate::part_plan::hinge_prints(self.design, self.graph);
        if !hinges.is_empty() {
            return self.hinge_prints(&hinges);
        }
        let mut base = Step::said(format!("Place `{}` (the base).", self.name(ground)));
        base.brings = vec![Come::onto(Item::Member(ground), None)];
        self.fastening = self.fastenings();
        for (at, &m) in self.order.order.iter().enumerate().skip(1) {
            if !self.chained.contains(&m) {
                self.member(at, m);
            }
        }
        let fastened = self.fastening.iter().filter(|f| !f.bench);
        self.lines.extend(fastened.map(Fastening::line));
        self.undo_lines();
        self.chain_lines();
        let mut steps = vec![base];
        steps.extend(self.numbered());
        steps
    }

    fn name(&self, m: usize) -> String {
        let known = self.names.get(m);
        known.cloned().unwrap_or_else(|| format!("part #{m}"))
    }

    fn place(&self, m: usize) -> Option<usize> {
        self.position.get(m).copied().flatten()
    }

    fn group(&self, m: usize) -> Option<usize> {
        self.group_of.get(m).copied().flatten()
    }

    /// Parts besides the base.
    fn mounted(&self) -> usize {
        self.order.order.len().saturating_sub(1)
    }

    fn kind(&self, connector: usize) -> Option<ConnectorKind> {
        self.design.connectors.get(connector).map(|c| c.kind)
    }

    /// The connectors of member `m`, each with the member across it.
    fn joins(&self, m: usize) -> impl Iterator<Item = (usize, usize)> + '_ {
        let edges = self.graph.edges.iter();
        edges
            .filter(move |e| e.a == m || e.b == m)
            .map(move |e| (e.connector, if e.a == m { e.b } else { e.a }))
    }

    /// The first line of the hardware of connector `c`, when it goes in on its own.
    fn fastened(&self, c: usize) -> Option<&Fastening> {
        self.fastening.iter().find(|f| f.connectors.contains(&c))
    }

    /// Where a later partner at place `p` comes in for a part outside its group, and what refers
    /// to that line: a member of a pre-assembled group comes in with the whole group, once its
    /// last member is done.
    fn entry(&self, p: usize) -> (usize, usize) {
        let member = self.order.order.get(p);
        let group = member.and_then(|&x| self.group(x));
        let last = group
            .and_then(|g| self.order.subassemblies.get(g))
            .and_then(|sub| sub.members.last())
            .and_then(|&last| self.place(last));
        match last {
            Some(q) => (q, self.mounted() + 1 + q),
            None => (p, p),
        }
    }

    /// The living hinges' prints, each one part with its two halves, and what is bonded to them.
    fn hinge_prints(&self, hinges: &[HingePrint]) -> Vec<Step> {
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

    /// The line of member `m`, the one at place `at`, and what goes with it.
    fn member(&mut self, at: usize, m: usize) {
        let group = self.group(m);
        let order = self.order;
        // A CARRY (`InsertionOrder::carries`): the closing member held one stroke short, its
        // guides in through it until their stops meet it, then all of them home together.
        let carry = order
            .carries
            .iter()
            .find(|c| group.is_none() && (c.closer == m || c.carriers.contains(&m)));
        if let Some(c) = carry {
            let step = self.carried(at, m, c);
            self.lines.push(Line {
                at,
                kind: LineKind::Part,
                step,
            });
            return;
        }
        let sub = group.and_then(|g| order.subassemblies.get(g));
        let step = match sub.filter(|sub| sub.members.first() == Some(&m)) {
            Some(sub) => self.bench_base(m, sub),
            None => self.part(at, m, group),
        };
        self.lines.push(Line {
            at,
            kind: LineKind::Part,
            step,
        });
        // (What is fastened on the bench is, before the group goes in.)
        let fastened = self.fastening.iter();
        let fastened = fastened.filter(|f| f.bench && f.at == at);
        let fastened: Vec<Line> = fastened.map(Fastening::line).collect();
        self.lines.extend(fastened);
        // The last member of a pre-assembled group: the whole group goes in.
        if let Some(sub) = sub.filter(|sub| sub.members.last() == Some(&m)) {
            let step = self.unit(at, sub);
            self.lines.push(Line {
                at,
                kind: LineKind::Group,
                step,
            });
        }
    }

    /// The first member of a group that is put together on its own.
    fn bench_base(&self, m: usize, sub: &Subassembly) -> Step {
        let who: Vec<String> = sub
            .members
            .iter()
            .map(|&x| format!("`{}`", self.name(x)))
            .collect();
        let last = sub.members.last().and_then(|&x| self.place(x));
        let onto = last.and_then(|at| self.unit_joins(at, sub).first().map(|&(_, _, o)| o));
        Step {
            place: Place::Bench,
            brings: vec![Come::onto(Item::Member(m), onto)],
            ..Step::said(format!(
                "Pre-assemble {} on their own (they go in together later): start with `{}`.",
                who.join(", "),
                self.name(m)
            ))
        }
    }

    /// How the group whose last member is at place `at` joins what is in: `(connector, member,
    /// other)`, but for what hardware of its own line joins.
    fn unit_joins(&self, at: usize, sub: &Subassembly) -> Vec<(usize, usize, usize)> {
        let mut joins: Vec<(usize, usize, usize)> = Vec::new();
        for &x in &sub.members {
            for (c, other) in self.joins(x) {
                let outside = self.group(other) != self.group(x);
                if outside
                    && self.fastened(c).is_none()
                    && self.place(other).is_some_and(|p| p < at)
                {
                    joins.push((c, x, other));
                }
            }
        }
        joins.sort_by_key(|&(c, x, o)| (rank(self.design, c), c, x, o));
        joins
    }

    /// A pre-assembled group goes in.
    fn unit(&mut self, at: usize, sub: &Subassembly) -> Step {
        let order = self.order;
        let name = |x: usize| self.name(x);
        let d = direction_words(sub.axis.map(|x| -x));
        let joins = self.unit_joins(at, sub);
        let what = group_name(&sub.members, &name);
        let items = self.motions.group(&sub.members);
        // A CARRIER GROUP goes in as one through the closing member; what it is fastened
        // to outside the group comes with the home stroke, as a single guide's does.
        let carrier = order
            .carries
            .iter()
            .find(|c| carrier_groups(c).contains(&sub.members));
        let closer = order
            .carries
            .iter()
            .find(|c| sub.members.contains(&c.closer));
        let path = sub.members.first().and_then(|b| order.rigid_paths.get(b));
        let held = |c: &Carry| scale(sub.axis, c.stroke);
        let mut step = match (closer, carrier) {
            (Some(c), _) => Step {
                stages: vec![vec![Move::coming(items, sub.axis, held(c))]],
                ..Step::said(self.carry_closer_line(c, &what, &d))
            },
            (None, Some(c)) => Step {
                stages: vec![vec![Move::coming(items, sub.axis, held(c))]],
                ..Step::said(self.carry_guide_line(c, &what, &d, &sub.members))
            },
            (None, None) => match path {
                None => Step {
                    stages: vec![vec![Move::coming(items, sub.axis, [0.0; 3])]],
                    ..Step::said(format!("Insert {what} as one unit, moving {d}."))
                },
                Some(path) => Step {
                    stages: self.motions.group_path(&sub.members, path),
                    ..Step::said(rigid_path_line(&format!("{what} as one unit"), path, &name))
                },
            },
        };
        if let Some(c) = closer {
            self.with_relaxed_springs(&mut step, c);
        }
        let glued = |e: &crate::assembly::AssemblyEdge| {
            sub.members.contains(&e.a)
                && sub.members.contains(&e.b)
                && self.kind(e.connector) == Some(ConnectorKind::Glued)
        };
        if carrier.is_some() && self.graph.edges.iter().any(glued) {
            step.text
                .insert_str(0, "Allow the group's adhesive joints to cure. ");
        }
        match carrier {
            Some(c) => {
                if carrier_groups(c).last() == Some(&sub.members) {
                    self.carry_home(c, &d, at, &mut step);
                }
            }
            None => {
                for (c, x, o) in joins {
                    let more = also(self.design, self.graph, c, x, o, &name);
                    step.text.push_str(&format!(" {more}."));
                }
            }
        }
        step
    }

    /// The closing member of a carry, or one of its guides, going in on its own.
    fn carried(&mut self, at: usize, m: usize, c: &Carry) -> Step {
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
    fn with_relaxed_springs(&self, step: &mut Step, c: &Carry) {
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
    fn carry_closer_line(&self, c: &Carry, what: &str, d: &str) -> String {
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
    fn carry_guide_line(&self, c: &Carry, what: &str, d: &str, members: &[usize]) -> String {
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
    fn carry_home(&mut self, c: &Carry, d: &str, at: usize, step: &mut Step) {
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
                let line = Step::about(format!(
                    "Release the hold on `{closer}`: with `{}` in, its end stops take the push of its spring(s) (allow any adhesive joint carrying the push to cure first).",
                    self.name(y)
                ), vec![Item::Member(c.closer)]);
                self.releases.push((at, line));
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

    /// How a member goes to a placed one: [`action`], but for what its hardware's own line says.
    fn action(&self, c: usize, m: usize, o: usize) -> String {
        let name = |x: usize| self.name(x);
        match (self.fastened(c), self.kind(c)) {
            (Some(f), Some(ConnectorKind::PanelMount)) => {
                let (who, onto) = (self.name(m), self.name(o));
                let nut = if f.before_its_part {
                    ", into its nut, and tighten it"
                } else {
                    ""
                };
                let is_part = |e: &crate::assembly::AssemblyEdge| e.connector == c && e.b == m;
                if self.graph.edges.iter().any(is_part) {
                    format!("Mount `{who}` through `{onto}`{nut}")
                } else {
                    format!("Put `{who}` over `{onto}`{nut}")
                }
            }
            (Some(_), Some(_)) => format!("Place `{}` on `{}`", self.name(m), self.name(o)),
            _ => action(self.design, self.graph, c, m, o, &name),
        }
    }

    /// Member `m` at place `at` goes in, onto what is there of its own `group`.
    fn part(&self, at: usize, m: usize, group: Option<usize>) -> Step {
        let (design, graph, order) = (self.design, self.graph, self.order);
        let name = |x: usize| self.name(x);
        // The connectors to parts already placed, and to parts that come later — inside a
        // pre-assembled group only to its own members (it joins the rest as one unit).
        let mut now: Vec<(usize, usize)> = Vec::new(); // (connector, other member)
        let mut later: Vec<(usize, usize)> = Vec::new(); // (when the later partner comes in, the step reference for it)
        for (c, other) in self.joins(m) {
            if group.is_some() && self.group(other) != group {
                continue;
            }
            match self.place(other) {
                Some(p) if p < at => now.push((c, other)),
                Some(p) if group.is_some() => later.push((p, p)),
                Some(p) => later.push(self.entry(p)),
                None => {}
            }
        }
        let placed: Vec<usize> = now.iter().map(|&(_, o)| o).collect();
        let dir = order
            .withdrawals
            .get(m)
            .copied()
            .flatten()
            .map(|w| direction_words([-w[0], -w[1], -w[2]]));
        // An L-shaped path: in along the reversed second leg, then the first leg reversed.
        let pre = order.withdrawal_pre.get(m).copied().flatten();
        let mut parts = Vec::new();
        if let Some(path) = order.fastener_paths.get(&m) {
            let vector = |v: [f64; 3]| format!("({:.6}, {:.6}, {:.6})", v[0], v[1], v[2]);
            let poses = path
                .poses
                .iter()
                .rev()
                .map(|pose| {
                    format!(
                        "{} mm at {:.6}°",
                        vector(pose.offset),
                        pose.angle.to_degrees(),
                    )
                })
                .collect::<Vec<_>>()
                .join(" → ");
            parts.push(format!(
                "Bring `{}` in tilted. Rotate about axis {} through {} mm while following the offsets from the seated pose. {poses}.",
                name(m), vector(path.axis), vector(path.pivot),
            ));
        }
        // (A pre-assembled group's own path is kept under its base, whose line is written
        // above: any other member of it was turned in on the bench.)
        if let Some(path) = order.rigid_paths.get(&m) {
            parts.push(rigid_path_line(&format!("`{}`", name(m)), path, &name));
        }
        let spring = order
            .spring_steps
            .iter()
            .find(|s| s.closer == m && s.action == MountAction::CompressCoil);
        let moving = match (dir, pre, spring) {
            (Some(d), _, Some(s)) => {
                self.against_coil(m, s, &d, &mut now, &mut parts);
                String::new()
            }
            (Some(d), Some((a, l)), _) => format!(
                ", moving {d}, then {} mm {} into place",
                fmt(l),
                direction_words([-a[0], -a[1], -a[2]])
            ),
            (Some(d), None, _) => format!(", moving {d}"),
            _ => String::new(),
        };
        // A carriage threaded in along its path from an open end, or its track over it (`th`'s
        // arc lengths are the carriage's in it).
        let threaded = order.threadings.get(&m);
        let over = threaded.filter(|th| th.track == m).and_then(|th| {
            let e = graph.edges.iter().find(|e| e.connector == th.connector)?;
            let ConnectorKind::PathRail { joint } = self.kind(th.connector)? else {
                return None;
            };
            Some((th.connector, name(e.b), joint))
        });
        let moving = match (threaded, &over) {
            (Some(th), Some((_, carriage, _))) => format!(
                ", the {} of its path (s = {}mm) first, until `{carriage}` is at its seat at s = {}mm",
                if th.entry <= 0.0 { "start" } else { "end" },
                fmt(th.entry),
                fmt(th.seat)
            ),
            (Some(th), None) => format!(
                ", in at the {} of its path (s = {}mm) and along the path to its seat at s = {}mm",
                if th.entry <= 0.0 { "start" } else { "end" },
                fmt(th.entry),
                fmt(th.seat)
            ),
            (None, _) => moving,
        };
        // The primary action: the strongest connector to a placed part (the one a threaded part
        // is led by, of several paths it rides).
        let led = |c: usize| threaded.is_some_and(|th| th.connector == c);
        now.sort_by_key(|&(c, o)| (rank(design, c), !led(c), c, o));
        let onto = now.first().map(|&(_, o)| o).or(placed.first().copied());
        let is_dovetail = |c: usize| matches!(self.kind(c), Some(ConnectorKind::Dovetail { .. }));
        // A part slid into dovetail sockets: one sentence for all its tails into one part, then
        // the screws / bolts that hold the slide.
        let dovetail_onto = now
            .first()
            .filter(|&&(c, _)| is_dovetail(c))
            .map(|&(_, o)| o);
        for (i, &(c, o)) in now.iter().enumerate() {
            if i == 0 {
                let text = match &over {
                    Some((rail, carriage, joint)) if *rail == c => format!(
                        "Thread `{}` over `{carriage}` as its track (`{carriage}` {})",
                        name(m),
                        range_words(design, *joint).trim_start_matches("it ")
                    ),
                    _ => self.action(c, m, o),
                };
                parts.push(format!("{text}{moving}."));
            } else if dovetail_onto == Some(o) && is_dovetail(c) {
                continue;
            } else if dovetail_onto.is_some()
                && matches!(
                    self.kind(c),
                    Some(
                        ConnectorKind::Bolted { .. }
                            | ConnectorKind::BoltedWithWasher { .. }
                            | ConnectorKind::Screw { .. }
                    )
                )
            {
                let fix = match self.kind(c) {
                    Some(ConnectorKind::Screw { .. }) => "screw",
                    _ => "bolt",
                };
                parts.push(format!(
                    "Then {fix} `{}` to `{}`: that holds the tail in its socket.",
                    name(m),
                    name(o)
                ));
            } else if self.fastened(c).is_none() {
                parts.push(format!("{}.", also(design, graph, c, m, o, &name)));
            }
        }
        if now.is_empty() && spring.is_none_or(|s| s.guide_entries.is_empty()) {
            // A held closing member: its spring step already says how long it is held.
            let held = order
                .spring_steps
                .iter()
                .any(|s| s.closer == m && s.held_until.is_some());
            let first_later = later
                .iter()
                .min()
                .map(|&(_, reference)| reference)
                .filter(|_| !held);
            parts.push(match first_later {
                Some(p) => format!(
                    "Put `{}` in place{moving}, and hold it there: nothing holds it until step \u{0}{p}\u{0}.",
                    name(m)
                ),
                None => format!("Put `{}` in place{moving}.", name(m)),
            });
        }
        // Bolts that would be in the way of a part first go in after it.
        let loose = |&(c, _): &(usize, usize)| {
            let later = |f: &&Fastening| !f.bench && !f.before_its_part && f.at > at;
            self.fastened(c).filter(later)
        };
        let waits: Vec<_> = now.iter().map(loose).collect();
        if let Some(until) = waits.iter().flatten().map(|f| (f.at, f.number)).min() {
            if waits.iter().all(Option::is_some) {
                parts.push(format!(
                    "Hold it there: nothing holds it until step \u{0}{}\u{0}.",
                    until.1
                ));
            }
        }
        if let Some(off) = self.motions.displaced(m) {
            let len = (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt();
            let u = [off[0] / len, off[1] / len, off[2] / len];
            parts.push(format!(
                "It goes in {} mm {} its final place (it is moved there in a later step).",
                fmt(len),
                offset_words(u)
            ));
        }
        Step {
            text: parts.join(" "),
            place: match group {
                Some(_) => Place::Bench,
                None => Place::Machine,
            },
            brings: vec![Come::onto(Item::Member(m), onto)],
            stages: self.motions.member(m, |o| placed.contains(&o)),
        }
    }

    /// Closing member `m` brought in moving `d` until it has compressed its coil: the words into
    /// `parts`, the guides it goes onto on the way out of `now`.
    fn against_coil(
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

    /// The hardware of the order in its lines.
    fn fastenings(&self) -> Vec<Fastening> {
        let (design, order) = (self.design, self.order);
        let name = |x: usize| self.name(x);
        order
            .hardware
            .chunk_by(|a, b| a.joins(b, design))
            .enumerate()
            .filter_map(|(k, together)| {
                let step = together.first()?;
                let [holds, held] = step.members.map(name);
                // The way in: the legs from the last to the first, each turned round.
                let way: Vec<String> = step
                    .legs
                    .iter()
                    .enumerate()
                    .rev()
                    .map(|(i, (axis, length))| {
                        let to = direction_words(axis.map(|x| -x));
                        if i + 1 == step.legs.len() {
                            to
                        } else {
                            format!("{} mm {to}", fmt(*length))
                        }
                    })
                    .collect();
                let way = way.join(", then ");
                let part = |i: usize| {
                    design
                        .standard_parts
                        .get(i)
                        .map(|p| format!("{} {}", p.kind.norm_reference(), p.designation))
                        .unwrap_or_default()
                };
                let in_before = |m: usize| self.place(m).is_some_and(|p| p < step.after);
                let number = 2 * order.order.len() + k;
                let mut before_its_part = false;
                // A bolt comes to what its head bears on, a nut to its panel.
                let mut onto = step.members[0];
                let mut text = match step.kind {
                    HardwareKind::Bolt { screw, washer } => {
                        onto = step.members[1];
                        let n = together.len();
                        let washer = washer.map_or_else(String::new, |w| {
                            let each = if n == 1 { "with" } else { "each with" };
                            format!(", {each} {} under the head,", part(w))
                        });
                        let (they, hold, go) = if n == 1 {
                            ("it", "holds", "goes")
                        } else {
                            ("they", "hold", "go")
                        };
                        let mut text = format!(
                            "Put in {n} x {}{washer} and tighten: {they} {hold} `{held}` to `{holds}`",
                            part(screw)
                        );
                        if step.path.is_none() {
                            text.push_str(&format!(" and {go} in {way}"));
                        }
                        // The same bolts in several steps: which ones these are.
                        let all = order.hardware.iter().filter(|h| h.same_as(step, design));
                        if all.count() > n {
                            let places: Vec<String> = together
                                .iter()
                                .filter_map(|h| {
                                    let c = design.connectors.get(h.connector)?;
                                    let [x, y, z] = world_interface_frame(
                                        design,
                                        self.graph,
                                        self.solved,
                                        c.a,
                                        h.members[0],
                                    )?
                                    .trans
                                    .map(fmt);
                                    Some(format!("({x}, {y}, {z}) mm"))
                                })
                                .collect();
                            if !places.is_empty() {
                                text.push_str(&format!(", at {}", and_list(&places)));
                            }
                        }
                        text.push('.');
                        text
                    }
                    HardwareKind::PanelNut => {
                        let nut = crate::assembly_export::panel_nut_sites(design, self.graph)
                            .iter()
                            .find(|s| s.connector == step.connector)
                            .map(|s| crate::assembly_export::panel_nut_name(design, self.graph, s))
                            .unwrap_or_default();
                        let moving = match step.path {
                            None => format!(", moving {way}"),
                            Some(_) => String::new(),
                        };
                        match self.place(step.members[1]) {
                            Some(p) if !in_before(step.members[1]) => {
                                before_its_part = true;
                                format!(
                                    "Put the nut `{nut}` in its place behind `{holds}`{moving}, and hold \
                                     it there until `{held}` is in (step \u{0}{p}\u{0})."
                                )
                            }
                            _ => format!(
                                "Turn the nut `{nut}` onto `{held}` from behind `{holds}`{moving}, and \
                                 tighten it."
                            ),
                        }
                    }
                };
                if let Some(path) = &step.path {
                    text.push(' ');
                    text.push_str(&rigid_path_line("it", path, &name));
                }
                // Side by side all the way in: every stage of one is a stage of all.
                let mut stages: Vec<Vec<Move>> = Vec::new();
                for h in together {
                    for (i, moves) in self.motions.hardware(h).into_iter().enumerate() {
                        match stages.get_mut(i) {
                            Some(stage) => stage.extend(moves),
                            None => stages.push(moves),
                        }
                    }
                }
                let brings = together
                    .iter()
                    .map(|h| Come::onto(Item::Hardware(h.connector), Some(onto)));
                Some(Fastening {
                    connectors: together.iter().map(|s| s.connector).collect(),
                    at: step.after.saturating_sub(1),
                    number,
                    displaced: step.displaced,
                    bench: step.bench,
                    before_its_part,
                    step: Step {
                        text,
                        place: match step.bench {
                            true => Place::Bench,
                            false => Place::Machine,
                        },
                        brings: brings.collect(),
                        stages,
                    },
                })
            })
            .collect()
    }

    /// The maneuvers' undo steps, last maneuver first at the same place.
    fn undo_lines(&mut self) {
        for (i, mv) in self.order.maneuvers.iter().enumerate().rev() {
            // The undo of one that came after `k` removals goes right after the place `r − k`.
            let at = self.mounted().saturating_sub(mv.after_removed);
            let who: Vec<String> = mv
                .members
                .iter()
                .map(|&m| format!("`{}`", self.name(m)))
                .collect();
            let back = [-mv.axis[0], -mv.axis[1], -mv.axis[2]];
            let how = match self.kind(mv.connector) {
                Some(ConnectorKind::Rest { .. }) => {
                    let onto = self
                        .graph
                        .edges
                        .iter()
                        .find(|e| e.connector == mv.connector)
                        .map(|e| format!("`{}`", self.name(e.a)))
                        .unwrap_or_default();
                    format!(" until it rests on {onto}")
                }
                Some(ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }) => {
                    " along its guides".into()
                }
                _ => String::new(),
            };
            let text = format!(
                "Move {} together {} mm {}{how}.",
                who.join(", "),
                fmt(mv.distance),
                direction_words(back)
            );
            self.lines.push(Line {
                at,
                kind: LineKind::Undo(i),
                step: Step {
                    stages: self.motions.undo(i),
                    ..Step::said(text)
                },
            });
        }
    }

    /// The rides' chains: each snapped together on its own, taken into its track as it was
    /// proven to go, and closed.
    fn chain_lines(&mut self) {
        use crate::ride_assembly::ChainInto;
        if self.chained.is_empty() {
            return;
        }
        let setups = crate::ride::setups(self.design, self.graph);
        for way in &self.order.chain_ways {
            let Some(Ok(setup)) = setups.get(way.ride) else {
                continue;
            };
            let carriers = crate::ride_motion::carriers(self.design, self.graph, setup);
            let of_chain = |m: &&usize| {
                matches!(
                    carriers.get(**m),
                    Some(crate::ride_motion::Carrier::Link(_))
                )
            };
            let members = self.chained.iter().filter(of_chain).copied();
            let mut members: Vec<(usize, usize)> =
                members.filter_map(|m| Some((self.place(m)?, m))).collect();
            members.sort_unstable();
            let (Some(&(first, _)), Some(&(last, _))) = (members.first(), members.last()) else {
                continue;
            };
            let link_of = |m: usize| match carriers.get(m) {
                Some(crate::ride_motion::Carrier::Link(k)) => setup.links.get(*k).copied(),
                _ => None,
            };
            let brings = members.iter().map(|&(_, m)| {
                let onto = link_of(m).filter(|&l| l != m);
                Come::onto(Item::Member(m), onto.or(Some(setup.track_member)))
            });
            // (A link is there before what it carries.)
            let mut brings: Vec<Come> = brings.collect();
            brings.sort_by_key(|c| c.onto != Some(Item::Member(setup.track_member)));
            let ends = [setup.links.last(), setup.links.first()];
            let ends: Vec<usize> = ends.into_iter().flatten().copied().collect();
            let end_names: Vec<String> = ends
                .iter()
                .map(|&m| format!("`{}`", self.name(m)))
                .collect();
            let locks = !self.design.joints.is_empty()
                && setup.joints.iter().any(|j| {
                    let spec = self.design.joints.get(j.joint);
                    spec.is_some_and(|s| s.lock().is_some())
                });
            let mut text = format!(
                "Snap the {} links of the chain together one after the other, in a straight line \
                 beside the machine, from `{}` to `{}`.",
                setup.links.len(),
                self.name(ends.last().copied().unwrap_or_default()),
                self.name(ends.first().copied().unwrap_or_default()),
            );
            if locks {
                text.push_str(
                    " Slide each joint's lock collar into its lock before the next link.",
                );
            }
            text.push_str(" Leave the last joint open.");
            self.lines.push(Line {
                at: first,
                kind: LineKind::Part,
                step: Step {
                    place: Place::Bench,
                    brings,
                    ..Step::said(text)
                },
            });
            let how = match &way.into {
                ChainInto::Lowered(links) => {
                    let mut ways: Vec<String> = links
                        .iter()
                        .map(|l| direction_words(l.out.map(|x| -x)))
                        .collect();
                    ways.dedup();
                    match ways.as_slice() {
                        [one] => format!("Lay the open chain into its track, moving {one}."),
                        _ => "Lay the open chain into its track, every link straight in from \
                              where the track is open."
                            .to_string(),
                    }
                }
                ChainInto::Threaded { entry, travel, .. } => format!(
                    "Put the open chain into its track at s = {} mm, link after link, and pull it \
                     on along the track until its head is back there. Hold the tensioner at {} mm.",
                    fmt(*entry),
                    fmt(*travel)
                ),
            };
            let (into, on) = self.motions.chain(way);
            self.lines.push(Line {
                at: last,
                kind: LineKind::Chain,
                step: Step {
                    stages: into,
                    ..Step::said(how)
                },
            });
            let mut text = format!(
                "Snap {} together with the tensioner slack: that closes the chain.",
                and_list(&end_names)
            );
            if locks {
                text.push_str(" Slide the last lock collar into its lock.");
            }
            let items = ends.iter().map(|&m| Item::Member(m)).collect();
            self.lines.push(Line {
                at: last,
                kind: LineKind::Closing,
                step: Step::about(text, items),
            });
            if let Some((far, stages)) = on {
                let text = format!(
                    "Release the tensioner and pull the closed chain {} mm on along its track.",
                    fmt(far)
                );
                self.lines.push(Line {
                    at: last,
                    kind: LineKind::Running,
                    step: Step {
                        stages,
                        ..Step::said(text)
                    },
                });
            }
        }
        let bench = self.fastening.iter();
        let on_links = |f: &&Fastening| {
            let at = self.order.order.get(f.at);
            f.bench && at.is_some_and(|m| self.chained.contains(m))
        };
        let bench: Vec<Line> = bench.filter(on_links).map(Fastening::line).collect();
        self.lines.extend(bench);
    }

    /// The lines of the springs that are not in a carry's: `(place, 0 before the lines there or
    /// 2 after them, the step)`.
    fn spring_lines(&self) -> Vec<(usize, u8, Step)> {
        let order = self.order;
        let mut out: Vec<(usize, u8, Step)> = Vec::new();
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
            let text = match spring.action {
                MountAction::CompressCoil => {
                    if let Some(travel) = spring.release_at_stop {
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
                    format!(
                        "Seat the relaxed spring #{site} on `{seat}` at ({x}, {y}, {z}) mm, moving {direction}. Hold it on the seat until `{closer}` makes contact."
                    )
                }
                MountAction::FlexLeaf => {
                    if !leaf_closures.insert(spring.closer) {
                        continue;
                    }
                    let hold = if let Some(travel) = spring.release_at_stop {
                        out.push((order.order.len(), 2, after(format!(
                            "After the keeper is secured, release the preload on `{closer}` onto the verified stop ({} mm opening travel).",
                            fmt(travel)
                        ))));
                        "Hold until the rail keeper is secured."
                    } else {
                        out.push((at, 2, after(format!(
                            "Release the preload on `{closer}` after it is secured and any adhesive carrying preload has cured."
                        ))));
                        "Hold until the pad is secured."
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
                | MountAction::CompressWave => match spring
                    .held_until
                    .and_then(|y| Some((y, self.entry(self.place(y)?))))
                {
                    Some((y, (at, until))) => {
                        // A HELD closing member: the release waits for the part that takes the
                        // push (once per closing member and part) and for any adhesive joint
                        // that carries it to cure.
                        if released.insert((spring.closer, y)) {
                            out.push((at, 2, after(format!(
                                "Release the hold on `{closer}`: with `{}` in, its end stops take the push of its spring(s) (allow any adhesive joint carrying the push to cure first).",
                                self.name(y)
                            ))));
                        }
                        format!(
                            "Seat spring #{site} on `{seat}`, moving {direction}. During installation of `{closer}`, compress it {stroke} mm with up to {force} N and HOLD `{closer}` there until `{}` is in (step \u{0}{until}\u{0}).",
                            self.name(y)
                        )
                    }
                    None => format!(
                        "Seat spring #{site} on `{seat}`, moving {direction}. During installation of `{closer}`, compress it {stroke} mm with up to {force} N and hold until the closure is secured."
                    ),
                },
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

    /// All lines in their order, their references to each other as step numbers.
    fn numbered(mut self) -> Vec<Step> {
        // Stable order: by assembly position; a part's line before an undo at the same place, and
        // hardware between the undo steps it went in between. A chain goes in after what was
        // fastened to its links on the bench, and before what goes in after it.
        let last = self.order.maneuvers.len();
        let end = self.order.order.len().saturating_sub(1);
        let chained = !self.chained.is_empty();
        self.lines.sort_by_key(|line| {
            let step = match line.kind {
                LineKind::Part | LineKind::Group => (0, 0),
                LineKind::Hardware { bench: true, .. } => (0, 0),
                LineKind::Hardware { .. } if chained && line.at == end => (3, 0),
                LineKind::Hardware { displaced, .. } => (1, 2 * (last - displaced.min(last))),
                LineKind::Undo(i) => (1, 2 * (last - i) - 1),
                LineKind::Chain => (2, 0),
                LineKind::Closing => (2, 1),
                LineKind::Running => (2, 2),
            };
            (line.at, step)
        });
        let springs = self.spring_lines();
        let line_kind: Vec<LineKind> = self.lines.iter().map(|l| l.kind).collect();
        let lines = self.lines.drain(..).enumerate();
        let mut indexed: Vec<_> = lines.map(|(i, l)| (l.at, 1, Some(i), l.step)).collect();
        let releases = self.releases.drain(..);
        indexed.extend(releases.map(|(at, step)| (at, 2, None, step)));
        indexed.extend(
            springs
                .into_iter()
                .map(|(at, when, step)| (at, when, None, step)),
        );
        indexed.sort_by_key(|(p, phase, i, _)| (*p, *phase, *i));
        // The final step number of each part's line (the ground is step 1).
        let r = self.mounted();
        let mut number: Vec<usize> = vec![0; 2 * self.order.order.len() + self.fastening.len()];
        for (k, (p, _, i, _)) in indexed.iter().enumerate() {
            let slots = match i.and_then(|i| line_kind.get(i)) {
                Some(LineKind::Part) => vec![*p],
                Some(LineKind::Group) => vec![r + 1 + *p],
                Some(LineKind::Hardware { number, .. }) => vec![*number],
                // Every part of the chain is in with the chain.
                Some(LineKind::Chain) => {
                    self.chained.iter().filter_map(|&m| self.place(m)).collect()
                }
                _ => Vec::new(),
            };
            for slot in slots {
                if let Some(n) = number.get_mut(slot) {
                    *n = k + 2;
                }
            }
        }
        let with_numbers = |text: &str| {
            let mut out = String::new();
            for (i, piece) in text.split('\u{0}').enumerate() {
                if i % 2 == 0 {
                    out.push_str(piece);
                } else {
                    let p: usize = piece.parse().unwrap_or(0);
                    out.push_str(&number.get(p).copied().unwrap_or(p + 1).to_string());
                }
            }
            out
        };
        let steps = indexed.into_iter().map(|(_, _, _, step)| Step {
            text: with_numbers(&step.text),
            ..step
        });
        steps.collect()
    }
}

/// A carry's CARRIER GROUPS ([`Carry::carrier_groups`]), each in its pre-assembly order: a record
/// from before carrier groups existed carries none, and then every guide goes in on its own (a
/// group of one).
fn carrier_groups(c: &Carry) -> Vec<Vec<usize>> {
    if c.carrier_groups.is_empty() {
        c.carriers.iter().map(|&g| vec![g]).collect()
    } else {
        c.carrier_groups.clone()
    }
}

fn spring_comes(s: &SpringStep) -> Come {
    Come::onto(Item::Spring(s.site), Some(s.seat))
}

/// A spring goes onto its first seat as long as it is when all is mounted: how it is compressed,
/// stretched or wound is in the words.
fn spring_goes_in(s: &SpringStep) -> Move {
    Move::coming(vec![Item::Spring(s.site)], s.approach.map(|x| -x), [0.0; 3])
}
