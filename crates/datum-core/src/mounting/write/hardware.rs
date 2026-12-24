//! The lines of the bolts and panel nuts.

use super::super::moves::{Come, Item, Move, Place, Step};
use super::super::{and_list, direction_words, fmt, rigid_path_line};
use super::{Line, LineKind, Writer};
use crate::assembly::world_interface_frame;
use crate::insertion::HardwareKind;

/// One line of hardware: a panel nut, or bolts that go in together
/// ([`crate::insertion::HardwareStep::joins`]).
pub(super) struct Fastening {
    pub(super) connectors: Vec<usize>,
    /// The parts it is fixed to.
    pub(super) holds: Vec<usize>,
    /// The assembly position of the last member in before it.
    pub(super) at: usize,
    /// What a reference to its step carries.
    pub(super) number: usize,
    pub(super) displaced: usize,
    pub(super) bench: bool,
    /// A panel nut that waits behind its panel for the part it is threaded onto.
    pub(super) before_its_part: bool,
    pub(super) step: Step,
}

impl Fastening {
    pub(super) fn line(&self) -> Line {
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

impl Writer<'_> {
    /// The hardware of the order in its lines.
    pub(super) fn fastenings(&self) -> Vec<Fastening> {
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
                    if !path.threaded_lead {
                        text.push_str(&format!(" From the last pose it goes {way} into its place."));
                    }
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
                // (What stands about is no step's: it goes onto the part that is.)
                let onto = match self.place(onto) {
                    Some(_) => onto,
                    None => step.members.into_iter().find(|&m| m != onto).unwrap_or(onto),
                };
                let brings = together
                    .iter()
                    .map(|h| Come::onto(Item::Hardware(h.connector), Some(onto)));
                Some(Fastening {
                    connectors: together.iter().map(|s| s.connector).collect(),
                    holds: self.motions.holds(step),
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
                        references: self.not_mounted(&step.members),
                        stages,
                    },
                })
            })
            .collect()
    }
}
