//! The bolts of an assembly WITHOUT located connectors, brought into the order of its parts.
//!
//! Such a bolt has no position: it stands on the `+Z` stack axis, its head on top of the two
//! parts it clamps ([`crate::accessibility::tool_room`]). So its place says nothing about its
//! own hole nor about another bolt, and it is judged by two things alone: its tool room, past
//! every other part that is in when it goes in, and its head, which is in the way of the
//! parts that come down after it. It also has to be long enough to get to the lower one of its two
//! parts ([`reach::Stacked`]).

use super::reach::{self, Reach};
use super::{
    sweep_pair, worst, HardwareKind, HardwareStep, InsertionOrder, OrderOutcome, StuckHardware,
    Sweep, RETRACTION_MARGIN_MM,
};
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::assembly_collision::{member_box, PRESS_FIT_ALLOWANCE};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::Design;

const UP: [f64; 3] = [0.0, 0.0, 1.0];

type Boxed = (Handle, Option<BBox>);

struct Bolt {
    connector: usize,
    kind: HardwareKind,
    name: String,
    members: [usize; 2],
    /// Its tool room and its head; `Err`: why they are not known.
    bodies: Result<[Boxed; 2], String>,
    reach: Reach,
}

/// How the bolts fit into an order of the members.
pub(super) enum Fitted {
    /// The members' order (the given one, unless a bolt asked for another) with the bolts.
    Order(Vec<usize>, Vec<HardwareStep>),
    /// Not at all: the verdict, the members still there, and the bolts that cannot go in.
    Stuck(Status, Vec<usize>, Vec<StuckHardware>),
    /// Some bolts are too short, or not shown to be long enough: what the search says of that.
    Short(Box<InsertionOrder>),
}

/// The bodies of one search: the members' solids, their boxes where the search gates on them.
pub(super) struct Stack<'a> {
    pub design: &'a Design,
    pub graph: &'a AssemblyGraph,
    pub solved: &'a SolveResult,
    pub handles: Vec<Option<Handle>>,
    pub gated: bool,
    pub sweep: Sweep,
}

impl Stack<'_> {
    fn bolts(&self, backend: &mut impl GeometryBackend) -> Vec<Bolt> {
        let named = crate::assembly_export::hardware(self.design, self.graph, vec![]);
        let mut bolts: Vec<Bolt> = Vec::new();
        let mut stacked = reach::Stacked::default();
        for f in named.fasteners {
            let e = &self.graph.edges[f.edge];
            let conn = &self.design.connectors[e.connector];
            let (Some(screw), false) = (
                conn.fastener(),
                bolts.iter().any(|b| b.connector == e.connector),
            ) else {
                continue;
            };
            let kind = HardwareKind::Bolt {
                screw,
                washer: conn.washer(),
            };
            let members = [e.a, e.b];
            let parts = members.map(|m| {
                let solid = self.handles.get(m).copied().flatten();
                crate::stacked_bolt::level(self.design, self.graph, self.solved, m, solid, backend)
            });
            let reach = stacked.reach(self.design, conn, parts, backend);
            bolts.push(Bolt {
                connector: e.connector,
                kind,
                name: f.name,
                members,
                bodies: self.bodies(backend, e.connector, members, screw),
                reach,
            });
        }
        bolts
    }

    fn bodies(
        &self,
        backend: &mut impl GeometryBackend,
        connector: usize,
        [a, b]: [usize; 2],
        screw: usize,
    ) -> Result<[Boxed; 2], String> {
        let solids = [a, b].map(|m| self.handles.get(m).copied().flatten());
        let room = crate::accessibility::tool_room(
            self.design,
            self.graph,
            self.solved,
            connector,
            (a, b),
            solids,
            backend,
        )?;
        let dims = &self.design.standard_parts[screw].dimensions;
        let head = ["head_diameter", "head_height"].map(|k| dims.get(k).map(|q| q.value));
        let [Some(diameter), Some(height)] = head else {
            return Err("its head has no dimensions".into());
        };
        let tool = room.build(backend, room.diameter)?;
        let head = crate::accessibility::ToolRoom {
            length: height,
            ..room
        }
        .build(backend, diameter)?;
        Ok([tool, head].map(|h| (h, self.boxed(backend, h))))
    }

    fn boxed(&self, backend: &mut impl GeometryBackend, h: Handle) -> Option<BBox> {
        self.gated.then(|| member_box(backend, h)).flatten()
    }

    /// `body` lifted by the sweep's whole height (or not at all) past `other`.
    fn past(
        &self,
        backend: &mut impl GeometryBackend,
        (body, bounds): Boxed,
        (other, others): Boxed,
        lifted: bool,
    ) -> Status {
        let (travel, samples) = if lifted {
            (self.sweep.retraction, self.sweep.samples)
        } else {
            (0.0, 1)
        };
        sweep_pair(
            backend,
            body,
            bounds.as_ref(),
            UP,
            travel,
            samples,
            other,
            others.as_ref(),
            false,
            PRESS_FIT_ALLOWANCE,
        )
    }

    /// Bring the bolts into the members' `order`: taking the stack apart from its end, each
    /// part once its own bolts are out, and a bolt before its time only where its head keeps
    /// the parts above it in. `status` is the members' own verdict: whether one leaves the
    /// others that are in.
    pub(super) fn fit<B: GeometryBackend>(
        &self,
        backend: &mut B,
        order: Vec<usize>,
        mut status: impl FnMut(&mut B, usize, &[bool]) -> Status,
    ) -> Fitted {
        let bolts = self.bolts(backend);
        if bolts.is_empty() {
            return Fitted::Order(order, Vec::new());
        }
        let names = crate::assembly::member_display_names(self.design, self.graph);
        let told = |why: &dyn Fn(&Bolt) -> Option<reach::Wrong>| {
            let stuck = |b: &Bolt| {
                let (blocker, why) = why(b)?;
                Some(StuckHardware {
                    connector: b.connector,
                    kind: b.kind,
                    blocker,
                    why,
                })
            };
            bolts.iter().filter_map(stuck).collect::<Vec<_>>()
        };
        let short = told(&|b| b.reach.refused(&b.name, b.members, &names));
        if !short.is_empty() {
            return Fitted::Short(Box::new(reach::no_order(short)));
        }
        let members: Vec<Option<Boxed>> = self
            .handles
            .iter()
            .map(|h| h.map(|h| (h, self.boxed(backend, h))))
            .collect();
        // Per bolt and member: its tool room past the member, and the member past its head.
        let n = members.len();
        let mut verdicts = vec![[Status::Pass; 2]; bolts.len() * n];
        for (i, b) in bolts.iter().enumerate() {
            for m in (0..n).filter(|m| !b.members.contains(m)) {
                verdicts[i * n + m] = match (&b.bodies, members[m]) {
                    (Ok([tool, head]), Some(body)) => [
                        self.past(backend, *tool, body, false),
                        self.past(backend, body, *head, true),
                    ],
                    _ => [Status::Indeterminate; 2],
                };
            }
            if b.bodies.is_err() {
                // (Nothing is known about it, whatever else is in.)
                for &m in &b.members {
                    verdicts[i * n + m][0] = Status::Indeterminate;
                }
            }
        }
        let tool = |i: usize, present: &[bool]| -> Status {
            (0..n)
                .filter(|&m| present[m])
                .map(|m| verdicts[i * n + m][0])
                .fold(Status::Pass, worst)
        };
        // The bolts in the reverse of the order they go in.
        let all: Vec<_> = bolts.iter().map(|b| (b.kind, b.members)).collect();
        let ranks = super::hardware::ranks(self.design, &all);
        let mut backwards: Vec<usize> = (0..bolts.len()).collect();
        backwards.sort_by_key(|&i| std::cmp::Reverse((ranks[i], i)));
        let mut present = vec![true; n];
        let mut fitted = vec![true; bolts.len()];
        let mut taken: Vec<Result<usize, usize>> = Vec::new(); // a member, or (`Err`) a bolt
        let mut open = false;
        loop {
            let left: Vec<usize> = order
                .iter()
                .rev()
                .copied()
                .filter(|&m| m != 0 && present[m])
                .collect();
            if left.is_empty() {
                break;
            }
            open = false;
            let mut leaves = None;
            let mut in_the_way = None;
            for &m in &left {
                let own = |i: &usize| fitted[*i] && bolts[*i].members.contains(&m);
                let own_out = (0..bolts.len())
                    .filter(own)
                    .map(|i| tool(i, &present))
                    .fold(Status::Pass, worst);
                let mut others = present.clone();
                others[m] = false;
                let st = worst(own_out, status(backend, m, &others));
                let heads: Vec<usize> = (0..bolts.len())
                    .filter(|&i| fitted[i] && !own(&i))
                    .filter(|&i| verdicts[i * n + m][1] != Status::Pass)
                    .collect();
                open |= st == Status::Indeterminate
                    || heads
                        .iter()
                        .any(|&i| verdicts[i * n + m][1] == Status::Indeterminate);
                if st == Status::Pass && heads.is_empty() {
                    leaves = Some(m);
                    break;
                }
                if st == Status::Pass && in_the_way.is_none() {
                    in_the_way = heads
                        .into_iter()
                        .find(|&i| tool(i, &present) == Status::Pass);
                }
            }
            if let Some(m) = leaves {
                for &i in &backwards {
                    if fitted[i] && bolts[i].members.contains(&m) {
                        fitted[i] = false;
                        taken.push(Err(i));
                    }
                }
                present[m] = false;
                taken.push(Ok(m));
                continue;
            }
            let free = in_the_way.or_else(|| {
                backwards
                    .iter()
                    .copied()
                    .find(|&i| fitted[i] && tool(i, &present) == Status::Pass)
            });
            let Some(i) = free else {
                return self.stuck(&bolts, &fitted, &present, open, |i, m| verdicts[i * n + m]);
            };
            fitted[i] = false;
            taken.push(Err(i));
        }
        let _ = open;
        let mut mounted = vec![0usize];
        let mut steps = Vec::new();
        for t in taken.into_iter().rev() {
            match t {
                Ok(m) => mounted.push(m),
                Err(i) => {
                    let b = &bolts[i];
                    let length = match b.kind {
                        HardwareKind::Bolt { screw, .. } => self.design.standard_parts[screw]
                            .dimensions
                            .get("length")
                            .map_or(0.0, |q| q.value),
                        HardwareKind::PanelNut => 0.0,
                    };
                    let [engaged, turning] = match b.reach {
                        Reach::Engaged { deep, turning } => [deep, turning],
                        _ => [0.0; 2],
                    };
                    steps.push(HardwareStep {
                        connector: b.connector,
                        kind: b.kind,
                        members: b.members,
                        after: mounted.len(),
                        bench: false,
                        displaced: 0,
                        legs: vec![(UP, self.sweep.retraction + length + RETRACTION_MARGIN_MM)],
                        engaged,
                        turning,
                        path: None,
                    });
                }
            }
        }
        let unknown = told(&|b| Some((None, b.reach.unknown(&b.name)?)));
        if unknown.is_empty() {
            return Fitted::Order(mounted, steps);
        }
        let why: Vec<&str> = unknown.iter().map(|s| s.why.as_str()).collect();
        Fitted::Short(Box::new(InsertionOrder {
            outcome: OrderOutcome::Indeterminate,
            detail: format!(
                "insertion order is indeterminate: {}; not silently reported as assemblable",
                why.join("; ")
            ),
            order: vec![0],
            stuck_hardware: unknown,
            ..Default::default()
        }))
    }

    fn stuck(
        &self,
        bolts: &[Bolt],
        fitted: &[bool],
        present: &[bool],
        open: bool,
        verdicts: impl Fn(usize, usize) -> [Status; 2],
    ) -> Fitted {
        let names = crate::assembly::member_display_names(self.design, self.graph);
        let mut verdict = if open {
            Status::Indeterminate
        } else {
            Status::Fail
        };
        let mut out = Vec::new();
        for (i, b) in bolts.iter().enumerate().filter(|(i, _)| fitted[*i]) {
            let blocker = (0..present.len())
                .filter(|&m| present[m])
                .find(|&m| verdicts(i, m)[0] == Status::Fail);
            let (blocker, why) = if let Some(m) = blocker {
                let mut why = format!(
                    "`{}` cannot be put in: `{}` (part #{m}) is in the way of its tool",
                    b.name, names[m]
                );
                if verdicts(i, m)[1] == Status::Fail {
                    why.push_str(", and does not pass its head either when the bolt goes in first");
                }
                (Some(m), why)
            } else {
                verdict = Status::Indeterminate;
                let why = match &b.bodies {
                    Err(why) => why.clone(),
                    Ok(_) => "the room for its tool could not be measured".to_string(),
                };
                (None, format!("`{}` is not shown to go in: {why}", b.name))
            };
            out.push(StuckHardware {
                connector: b.connector,
                kind: b.kind,
                blocker,
                why,
            });
        }
        let left = (1..present.len()).filter(|&m| present[m]).collect();
        Fitted::Stuck(verdict, left, out)
    }
}
