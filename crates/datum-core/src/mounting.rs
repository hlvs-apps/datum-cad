//! MOUNTING INSTRUCTIONS generated from a VERIFIED insertion order.
//!
//! The assembly-graph instructions ([`crate::assembly::instructions`]) list the parts in
//! connector order, which says nothing about whether they can go in that way. These are
//! written from the order the insertion search CERTIFIED ([`crate::insertion`]): every
//! step's part was swept along the recorded direction against every part placed before
//! it, so following the steps cannot jam. Each step names:
//!
//! - the part and the way it moves in (the opposite of its certified withdrawal, in
//!   words: "down (−Z)", "toward +X", …);
//! - what to do for its connector to the parts already there: screw a printed screw in
//!   ("about 5 turns until it seats"), lay a hub on its pin, slide a carriage onto its
//!   guide, set a part down;
//! - a part that nothing placed yet holds ("hold it until step 4"), when its connectors
//!   are only to parts that come later.
//!
//! Every step also says what MOVES in it ([`moves`]), for who shows the mounting.
//!
//! Kernel-free and deterministic: it only reads the order, the directions and the IR.

mod motions;
pub mod moves;
mod write;

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::insertion::InsertionOrder;
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::mounting_pose::Deliverable;
use moves::{Item, Move, Place, Step};
use write::Writer;

/// The mounting instructions, step by step (step 1 places the ground).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mounting {
    pub steps: Vec<Step>,
}

impl Mounting {
    /// Numbered lines (1-based).
    pub fn render(&self) -> String {
        let mut out = String::new();
        for (i, s) in self.steps.iter().enumerate() {
            out.push_str(&format!("{}. {}\n", i + 1, s.text));
        }
        out
    }
}

/// Whether a design gets the mechanism-specific mounting instructions and search.
pub fn applies(design: &Design) -> bool {
    !design.screws.is_empty() || !design.mech_joints.is_empty()
}

/// The direction a part MOVES while it goes in (`d`, a unit world vector), in words.
pub fn direction_words(d: [f64; 3]) -> String {
    let names = [
        ([0.0, 0.0, -1.0], "down (−Z)"),
        ([0.0, 0.0, 1.0], "up (+Z)"),
        ([1.0, 0.0, 0.0], "toward +X"),
        ([-1.0, 0.0, 0.0], "toward −X"),
        ([0.0, 1.0, 0.0], "toward +Y"),
        ([0.0, -1.0, 0.0], "toward −Y"),
    ];
    for (v, w) in names {
        let dot = v[0] * d[0] + v[1] * d[1] + v[2] * d[2];
        if dot >= 1.0 - 1e-6 {
            return w.to_string();
        }
    }
    // A face diagonal (two components ±1/√2, one zero): named by its two axes.
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let comps: Vec<String> = (0..3)
        .filter(|&k| (d[k].abs() - h).abs() < 1e-6)
        .map(|k| {
            format!(
                "{}{}",
                if d[k] > 0.0 { "+" } else { "−" },
                ["X", "Y", "Z"][k]
            )
        })
        .collect();
    if comps.len() == 2 && (0..3).filter(|&k| d[k].abs() < 1e-6).count() == 1 {
        return format!("diagonally toward {} {}", comps[0], comps[1]);
    }
    format!("along ({:.3}, {:.3}, {:.3})", d[0], d[1], d[2])
}

fn rigid_path_line(
    what: &str,
    path: &crate::insertion::RigidPath,
    name: &impl Fn(usize) -> String,
) -> String {
    let vec = |v: [f64; 3]| format!("({:.6}, {:.6}, {:.6})", v[0], v[1], v[2]);
    let mut line = format!("Guide {what} through these poses in order. Offsets are measured from its seated pose in millimetres. Rotate about the stated axes through {} mm and interpolate each orientation along the shortest arc as you move.", vec(path.pivot));
    for (i, j) in path.joints.iter().enumerate() {
        let who = group_name(&j.members, name);
        let how = if j.angular {
            "turn about"
        } else {
            "slide along"
        };
        line.push_str(&format!(" For joint {}, {how} axis {} through {} mm to move {who} by the specified displacement from its seated position.", i + 1, vec(j.axis), vec(j.origin)));
    }
    let poses = path
        .poses
        .iter()
        .rev()
        .map(|p| {
            let a = p.rotation[0].hypot(p.rotation[1]).hypot(p.rotation[2]);
            let orientation = if a == 0.0 {
                "seated orientation".to_owned()
            } else {
                format!(
                    "{:.6}° about {}",
                    a.to_degrees(),
                    vec(p.rotation.map(|v| v / a))
                )
            };
            let joint = path
                .joints
                .iter()
                .enumerate()
                .map(|(i, j)| {
                    if j.angular {
                        format!(" with joint {} at {:.6}°", i + 1, p.joints[i].to_degrees())
                    } else {
                        format!(" with joint {} at {:.6} mm", i + 1, p.joints[i])
                    }
                })
                .collect::<String>();
            format!("{} mm at {orientation}{joint}", vec(p.offset))
        })
        .collect::<Vec<_>>()
        .join(" → ");
    line.push_str(&format!(" {poses}."));
    if path.threaded_lead {
        line.push_str(" The last pose lines up the threads for the axial turn into the hole.");
    }
    line
}

/// Generate the mounting instructions for an ORDERED insertion result.
pub fn instructions(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    order: &InsertionOrder,
) -> Mounting {
    match &order.mounting_pose {
        None => steps_at(design, graph, solved, order),
        Some(pose) => in_mounting_pose(design, graph, order, pose, None),
    }
}

/// [`instructions`] with every step written out. `mounted`: the deliverable in the pose its
/// parts are put together in ([`InsertionOrder::mounting_pose`]), when that is not the emitted
/// one; the steps before the travel are about ITS members, connectors and springs. (The
/// instructions name another emitted pose instead, whose own they are.)
pub fn every_step(
    emitted: &Deliverable<'_>,
    mounted: Option<&Deliverable<'_>>,
    order: &InsertionOrder,
) -> Mounting {
    let Deliverable {
        design,
        graph,
        solved,
    } = emitted;
    match &order.mounting_pose {
        None => steps_at(design, graph, solved, order),
        Some(pose) => in_mounting_pose(design, graph, order, pose, mounted),
    }
}

/// The steps at the pose the order belongs to.
fn steps_at(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    order: &InsertionOrder,
) -> Mounting {
    Mounting {
        steps: Writer::new(design, graph, solved, order).write(),
    }
}

/// The instructions of a deliverable put together in another pose than the emitted one: the
/// steps of that pose (`there`; without it another emitted pose's are only referred to, they are
/// listed with it), then the motion from there.
fn in_mounting_pose(
    design: &Design,
    graph: &AssemblyGraph,
    order: &InsertionOrder,
    pose: &crate::mounting_pose::MountingPose,
    there: Option<&Deliverable<'_>>,
) -> Mounting {
    let names = crate::assembly::member_display_names(design, graph);
    let member = match (names.get(pose.member), graph.parts.get(pose.member)) {
        (Some(n), Some(p)) => crate::assembly::labelled(design, p.shape, n),
        _ => format!("part #{}", pose.member),
    };
    let mut steps = match (there, pose.emitted) {
        (Some(there), _) => steps_at(&there.design, &there.graph, &there.solved, order).steps,
        (None, Some(number)) => vec![Step {
            text: format!(
                "Put the parts together as emitted pose #{number}: it is the same machine, and its \
                 mounting instructions are the verified ones."
            ),
            ..Step::default()
        }],
        (None, None) => {
            let back = crate::mounting_pose::set_back(design, pose.joint, pose.at);
            let solved = crate::assembly::solve(&back, graph);
            steps_at(&back, graph, &solved, order).steps
        }
    };
    let mut line = format!(
        "Move `{member}` {}, into the emitted pose.",
        pose.travel_words()
    );
    let named = |m: usize| {
        names
            .get(m)
            .map_or_else(|| format!("#{m}"), |n| format!("`{n}`"))
    };
    if let Some(words) = pose.unchecked_words(&named) {
        line.push_str(&format!(" {words}."));
    }
    steps.push(Step {
        text: line,
        place: Place::Travel,
        stages: vec![vec![Move::still(vec![Item::Member(pose.member)])]],
        ..Step::default()
    });
    Mounting { steps }
}

/// How a unit is named in an instruction: a single part, or the pre-assembled group its
/// `members` are put together into (the base first).
fn group_name(members: &[usize], name: &dyn Fn(usize) -> String) -> String {
    match members {
        [one] => format!("`{}`", name(*one)),
        _ => format!(
            "the pre-assembled group (`{}` with {} more part(s))",
            members.first().map(|&x| name(x)).unwrap_or_default(),
            members.len().saturating_sub(1)
        ),
    }
}

/// `a`, `a and b`, `a, b and c`.
pub(crate) fn and_list(items: &[String]) -> String {
    match items {
        [] => String::new(),
        [one] => one.clone(),
        [rest @ .., last] => format!("{} and {last}", rest.join(", ")),
    }
}

/// Where a displaced part sits relative to its final place, in words.
fn offset_words(u: [f64; 3]) -> String {
    let w = direction_words(u);
    match w.as_str() {
        "up (+Z)" => "above".into(),
        "down (−Z)" => "below".into(),
        other => format!("{other} of"),
    }
}

/// Which connector of a step is its primary action (lower first).
fn rank(design: &Design, c: usize) -> u8 {
    match design.connectors.get(c).map(|c| c.kind) {
        Some(ConnectorKind::Screw { .. }) => 0,
        Some(
            ConnectorKind::Slide { .. }
            | ConnectorKind::Rail { .. }
            | ConnectorKind::PathRail { .. }
            | ConnectorKind::Dovetail { .. },
        ) => 1,
        Some(ConnectorKind::Pivot { .. }) => 2,
        Some(ConnectorKind::Rest { .. }) => 3,
        _ => 4,
    }
}

/// A secondary connection of a step's part to an already placed one, as a sentence.
fn also(
    design: &Design,
    graph: &AssemblyGraph,
    c: usize,
    m: usize,
    o: usize,
    name: &dyn Fn(usize) -> String,
) -> String {
    let (who, onto) = (name(m), name(o));
    let m_is_second = graph
        .edges
        .iter()
        .find(|e| e.connector == c)
        .is_some_and(|e| e.b == m);
    match design.connectors.get(c).map(|c| c.kind) {
        Some(ConnectorKind::Pivot { joint }) if m_is_second => format!(
            "`{who}` now also sits on its pin on `{onto}` ({})",
            range_words(design, joint)
        ),
        Some(ConnectorKind::Pivot { joint }) => format!(
            "`{who}` is also the pivot pin of `{onto}` ({})",
            range_words(design, joint)
        ),
        // `slide(guide, carriage)` / `rail(guide, carriage)`: the second operand slides.
        Some(ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint }) if m_is_second => {
            format!(
                "`{who}` now also slides on `{onto}` ({})",
                range_words(design, joint)
            )
        }
        Some(ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint }) => format!(
            "`{who}` is also the guide of `{onto}` ({})",
            range_words(design, joint)
        ),
        Some(ConnectorKind::PathRail { joint }) if m_is_second => format!(
            "`{who}` now also travels along its path on `{onto}` ({})",
            range_words(design, joint)
        ),
        Some(ConnectorKind::PathRail { joint }) => format!(
            "`{who}` is also the track of `{onto}` ({})",
            range_words(design, joint)
        ),
        // `rest(support, part)`: the second operand is the one that rests.
        Some(ConnectorKind::Rest { .. }) if m_is_second => {
            format!("`{who}` now also rests on `{onto}`")
        }
        Some(ConnectorKind::Rest { .. }) => format!("`{onto}` now also rests on `{who}`"),
        // A screw connector's first operand is the hole part, its second the screw (in
        // either source order).
        Some(ConnectorKind::Screw { .. }) if m_is_second => {
            format!("`{who}` is also screwed into `{onto}`: turn it in as well until it seats")
        }
        Some(ConnectorKind::Screw { .. }) => format!(
            "`{who}` is also screwed onto the thread of `{onto}`: turn it on as well until it seats"
        ),
        Some(k) => format!("`{who}` is also joined to `{onto}` ({})", k.name()),
        None => format!("`{who}` is also joined to `{onto}`"),
    }
}

/// The action text of connector `c` for member `m` going in against `o`.
fn action(
    design: &Design,
    graph: &AssemblyGraph,
    c: usize,
    m: usize,
    o: usize,
    name: &dyn Fn(usize) -> String,
) -> String {
    let _ = graph;
    let Some(conn) = design.connectors.get(c) else {
        return format!("Fit `{}` to `{}`", name(m), name(o));
    };
    let (who, onto) = (name(m), name(o));
    // Which operand side `m` is: the connector's first operand is the receiving side.
    let m_is_second = graph
        .edges
        .iter()
        .find(|e| e.connector == c)
        .is_some_and(|e| e.b == m);
    match conn.kind {
        ConnectorKind::Screw { screw } => {
            let Some(spec) = design.screws.get(screw) else {
                return format!("Screw `{who}` into `{onto}`");
            };
            let t = &design.threads[spec.thread];
            let turns = (spec.engaged / t.pitch * 2.0).round() / 2.0;
            let size = format!("M{} x {}", fmt(t.d), fmt(t.pitch));
            if m_is_second {
                format!(
                    "Screw `{who}` into `{onto}` ({size}, about {} turns, until it seats)",
                    fmt(turns)
                )
            } else {
                format!(
                    "Screw `{who}` onto the thread of `{onto}` ({size}, about {} turns, until it \
                     seats)",
                    fmt(turns)
                )
            }
        }
        ConnectorKind::Pivot { joint } => {
            let range = range_words(design, joint);
            if m_is_second {
                format!("Lay `{who}` onto its pin on `{onto}` ({range})")
            } else {
                format!("Pass `{who}` through `{onto}` as its pivot pin ({range})")
            }
        }
        ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint } => {
            let range = range_words(design, joint);
            if m_is_second {
                format!("Slide `{who}` onto its guide on `{onto}` ({range})")
            } else {
                format!("Push `{who}` into `{onto}` as its guide ({range})")
            }
        }
        ConnectorKind::PathRail { joint } => {
            let range = range_words(design, joint);
            if m_is_second {
                format!("Thread `{who}` onto its guide on `{onto}` ({range})")
            } else {
                format!("Lay `{who}` under `{onto}` as its track ({range})")
            }
        }
        ConnectorKind::Rest { .. } => {
            if m_is_second {
                format!("Set `{who}` down on `{onto}` (it rests there by its weight)")
            } else {
                format!("Slide `{who}` under `{onto}` so `{onto}` rests on it")
            }
        }
        ConnectorKind::Glued => format!("Bond `{who}` to `{onto}` with adhesive"),
        ConnectorKind::Nested => format!("Seat `{who}` in its pocket in `{onto}`"),
        ConnectorKind::Dovetail { .. } => {
            let edges: Vec<_> = graph
                .edges
                .iter()
                .filter(|e| (e.a == m && e.b == o) || (e.a == o && e.b == m))
                .filter(|e| {
                    design
                        .connectors
                        .get(e.connector)
                        .is_some_and(|k| matches!(k.kind, ConnectorKind::Dovetail { .. }))
                })
                .collect();
            let tails = edges.len();
            // A stacked LAP joint (`lap_dovetail`): the part is lowered onto the other, its
            // tails into their sockets and its sockets over the other's tails at once, until
            // its layer rests on the lap.
            let is_lap = |c: usize| {
                design.connectors.get(c).is_some_and(|k| match k.kind {
                    ConnectorKind::Dovetail { dovetail } => {
                        design.dovetails.get(dovetail).is_some_and(|d| d.dims.lap)
                    }
                    _ => false,
                })
            };
            if !edges.is_empty() && edges.iter().all(|e| is_lap(e.connector)) {
                let own = edges.iter().filter(|e| e.b == m).count();
                let over = tails - own;
                let plural = |n: usize, one: &str, many: &str| {
                    if n == 1 {
                        format!("its dovetail {one}")
                    } else {
                        format!("its {n} dovetail {many}")
                    }
                };
                let mut what = Vec::new();
                if own > 0 {
                    let into = if own == 1 {
                        "its socket"
                    } else {
                        "their sockets"
                    };
                    what.push(format!(
                        "{} into {into} in `{onto}`",
                        plural(own, "tail", "tails")
                    ));
                }
                if over > 0 {
                    what.push(format!(
                        "{} over {} of `{onto}`",
                        plural(over, "socket", "sockets"),
                        if over == 1 { "the tail" } else { "the tails" }
                    ));
                }
                return format!(
                    "Lower `{who}` onto `{onto}` ({}) until it rests on the lap",
                    what.join(" and ")
                );
            }
            match (tails, m_is_second) {
                (1, true) => format!(
                    "Slide the dovetail tail of `{who}` into its socket in `{onto}` until it \
                     sits on the stop ledge"
                ),
                (n, true) => format!(
                    "Slide the {n} dovetail tails of `{who}` into their sockets in `{onto}` until \
                     they sit on the stop ledges"
                ),
                (1, false) => format!(
                    "Slide the dovetail socket of `{who}` over the tail of `{onto}` until the \
                     tail sits on the stop ledge"
                ),
                (n, false) => format!(
                    "Slide the {n} dovetail sockets of `{who}` over the tails of `{onto}` until \
                     the tails sit on the stop ledges"
                ),
            }
        }
        ConnectorKind::PanelMount => {
            format!("Mount `{who}` through `{onto}` and tighten its panel nut from behind")
        }
        ConnectorKind::Bolted { .. } => format!("Bolt `{who}` to `{onto}`"),
        ConnectorKind::BoltedWithWasher { .. } => {
            format!("Bolt `{who}` to `{onto}` with the plain washer under the screw head")
        }
        k => format!("Fit `{who}` to `{onto}` ({})", k.name()),
    }
}

/// A joint's range in words.
fn range_words(design: &Design, joint: usize) -> String {
    let Some(spec) = design.mech_joints.get(joint) else {
        return "free".into();
    };
    match (spec.kind, spec.range) {
        (MechKind::Pivot, None) => "it turns freely".into(),
        (MechKind::Pivot, Some((lo, hi))) => format!(
            "it turns from {}° to {}°",
            fmt(lo.to_degrees()),
            fmt(hi.to_degrees())
        ),
        (MechKind::PathRail { rail }, Some((lo, hi))) => {
            let at = |v: f64| design.path_rails.get(rail).map_or(v, |r| r.shown(v));
            format!(
                "it travels along its path from s = {}mm to s = {}mm",
                fmt(at(lo)),
                fmt(at(hi))
            )
        }
        (_, Some((lo, hi))) => format!("it travels from {}mm to {}mm", fmt(lo), fmt(hi)),
        (_, None) => "free".into(),
    }
}

/// A number with up to 2 decimals, trailing zeros dropped.
pub(crate) fn fmt(v: f64) -> String {
    let t = format!("{v:.2}");
    let t = t.trim_end_matches('0').trim_end_matches('.');
    if t == "-0" {
        "0".into()
    } else {
        t.into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::build_graph;

    fn design_of(src: &str) -> Design {
        let r = crate::pipeline::compile(src);
        let errors: Vec<String> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .map(|d| format!("{:?} {}", d.code, d.message))
            .collect();
        assert!(errors.is_empty(), "the design must compile: {errors:?}");
        r.design.expect("a design")
    }

    // Value: protects=a bolt put in on the bench is listed before its group goes in, also when a
    // part had to be moved aside later in the search; fails_when=every bolt line is sorted among
    // the undo steps by how many maneuvers stood when it was taken out (the group goes in first,
    // then its bolt); why_new=it did; seam=an order written by hand; no_claim=that this order is
    // one the search finds.
    #[test]
    fn a_bolt_on_the_bench_comes_before_its_group_goes_in() {
        let d = design_of(
            r#"
struct Hole { d: Length }
struct Seat { d: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let base = box(80mm, 40mm, 5mm);
    let low = move(box(20mm, 20mm, 8mm), 0mm, 0mm, 5mm);
    let high = move(box(20mm, 20mm, 4mm), 0mm, 0mm, 13mm);
    let board = move(box(20mm, 20mm, 4mm), 40mm, 0mm, 5mm);
    let joint = move(m, 10mm, 10mm, 13mm);
    let foot = move(m, 5mm, 5mm, 5mm);
    let rest_at = move(m, 50mm, 10mm, 5mm);
    glue(provide(base.a, Seat { d: 1mm }, foot), provide(low.a, Seat { d: 1mm }, foot));
    bolt(provide(low.h, Hole { d: 3mm }, joint), provide(high.h, Hole { d: 3mm }, joint), cap_screw(M3, 8));
    rest(provide(base.r, Seat { d: 1mm }, rest_at), provide(board.r, Seat { d: 1mm }, rest_at));
    emit assembly(base, low, high, board);
}
"#,
        );
        let graph = build_graph(&d);
        let solved = crate::assembly::solve(&d, &graph);
        let up = [0.0, 0.0, 1.0];
        let screw = d.connectors.iter().find_map(|c| c.fastener()).unwrap();
        let order = InsertionOrder {
            outcome: crate::insertion::OrderOutcome::Ordered,
            order: vec![0, 3, 1, 2],
            withdrawals: vec![None, Some(up), Some(up), Some(up)],
            withdrawal_pre: vec![None; 4],
            subassemblies: vec![crate::insertion::Subassembly {
                members: vec![1, 2],
                axis: up,
            }],
            maneuvers: vec![crate::insertion::Maneuver {
                members: vec![3],
                axis: up,
                distance: 5.0,
                after_removed: 2,
                connector: 2,
            }],
            hardware: vec![crate::insertion::HardwareStep {
                connector: 1,
                kind: crate::insertion::HardwareKind::Bolt {
                    screw,
                    washer: None,
                },
                members: [1, 2],
                after: 4,
                bench: true,
                displaced: 0,
                legs: vec![(up, 40.0)],
                engaged: 5.0,
                turning: 5.0,
                path: None,
            }],
            ..Default::default()
        };
        let steps = instructions(&d, &graph, &solved, &order).steps;
        let at = |what: &str| {
            steps
                .iter()
                .position(|s| s.text.contains(what))
                .unwrap_or_else(|| panic!("no `{what}`: {steps:#?}"))
        };
        assert!(
            at("Put in 1 x ISO 4762 M3x8") < at("the pre-assembled group"),
            "{steps:#?}"
        );
    }

    // Value: protects=a bolt that holds a group to a bought part on what the group goes onto is tightened
    // when the group is there, and does not come along with it; fails_when=only the members of its connector
    // count and the bought one is none (the bolt is in before its group goes in, and moves with it);
    // why_new=the bolts of a group were all its own; seam=an order written by hand; no_claim=that a search
    // finds this one
    #[test]
    fn a_bolt_to_what_a_group_goes_onto_comes_after_the_group() {
        let d = design_of(
            r#"
struct Hole { d: Length }
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let base = box(80mm, 40mm, 5mm);
    let low = move(box(20mm, 20mm, 8mm), 0mm, 0mm, 5mm);
    let high = move(box(20mm, 20mm, 4mm), 0mm, 0mm, 13mm);
    let wall = reference(move(box(20mm, 4mm, 20mm), 0mm, 20mm, 5mm));
    let on = move(m, 5mm, 5mm, 13mm);
    let under = move(m, 10mm, 22mm, 5mm);
    let side = move(rotate(m, 1, 0, 0, -90deg), 10mm, 20mm, 9mm);
    glue(provide(low.b, Seat { d: 1mm }, on), provide(high.b, Seat { d: 1mm }, on));
    glue(provide(base.w, Seat { d: 1mm }, under), provide(wall.w, Seat { d: 1mm }, under));
    bolt(provide(low.h, Hole { d: 3mm }, side), provide(wall.h, Hole { d: 3mm }, side), cap_screw(M3, 8));
    emit assembly(base, low, high, wall);
}
"#,
        );
        let graph = build_graph(&d);
        let solved = crate::assembly::solve(&d, &graph);
        let up = [0.0, 0.0, 1.0];
        let order = InsertionOrder {
            order: vec![0, 1, 2],
            withdrawals: vec![None, Some(up), Some(up), None],
            withdrawal_pre: vec![None; 4],
            subassemblies: vec![crate::insertion::Subassembly {
                members: vec![1, 2],
                axis: up,
            }],
            hardware: vec![crate::insertion::HardwareStep {
                connector: 2,
                kind: crate::insertion::HardwareKind::Bolt {
                    screw: d.connectors[2].fastener().expect("a screw"),
                    washer: None,
                },
                members: [1, 3],
                after: 3,
                bench: true,
                displaced: 0,
                legs: vec![([0.0, 1.0, 0.0], 40.0)],
                engaged: 4.0,
                turning: 4.0,
                path: None,
            }],
            ..Default::default()
        };
        let steps = instructions(&d, &graph, &solved, &order).steps;
        let at = |what: &str| steps.iter().position(|s| s.text.contains(what));
        let (led, bolted) = (at("the pre-assembled group"), at("Put in 1 x"));
        assert!(led.is_some() && led < bolted, "{steps:#?}");
        let mut moved = steps[led.unwrap()].stages.iter().flatten();
        assert!(
            moved.all(|m| !m.items.contains(&Item::Hardware(2))),
            "{steps:#?}"
        );
    }

    // Value: protects=a gate that is swung open for a part takes along the hardware that is on it
    // by then, whether that was put in on the bench or on the machine, and none that comes later;
    // fails_when=the bench hardware stays behind in the air, or a bolt moves in a step before the
    // one that brings it (the viewer refuses such a mounting altogether); why_new=no design has
    // both; seam=an order written by hand; no_claim=that the search finds this one.
    #[test]
    fn an_opened_joint_takes_along_the_hardware_that_is_in() {
        let d = design_of(
            r#"
struct Hole { d: Length }
struct Seat { d: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let pin = cylinder(4mm, 20mm, z);
    let frame = fuse(move(box(80mm, 40mm, 5mm), -10mm, -10mm, -5mm), pin);
    let bore = cylinder(4.4mm, 6mm, z);
    let gate = cut(move(box(40mm, 10mm, 6mm), -5mm, -5mm, 0mm), bore);
    let pad = move(box(20mm, 10mm, 4mm), 15mm, -5mm, 6mm);
    let key = move(box(10mm, 10mm, 4mm), 50mm, 15mm, 0mm);
    pivot(provide(frame.pin, Seat { d: 4mm }, pin), provide(gate.bore, Seat { d: 4.4mm }, bore), -90deg, 0deg);
    let a = move(m, 20mm, 0mm, 6mm);
    let b = move(m, 30mm, 0mm, 6mm);
    bolt(provide(gate.a, Hole { d: 3mm }, a), provide(pad.a, Hole { d: 3mm }, a), cap_screw(M3, 8));
    bolt(provide(gate.b, Hole { d: 3mm }, b), provide(pad.b, Hole { d: 3mm }, b), cap_screw(M3, 8));
    let foot = move(m, 55mm, 20mm, 0mm);
    glue(provide(frame.k, Seat { d: 1mm }, foot), provide(key.k, Seat { d: 1mm }, foot));
    emit assembly(frame, gate, pad, key);
}
"#,
        );
        let graph = build_graph(&d);
        let solved = crate::assembly::solve(&d, &graph);
        let up = [0.0, 0.0, 1.0];
        let bolt = |connector: usize, after: usize, bench: bool| crate::insertion::HardwareStep {
            connector,
            kind: crate::insertion::HardwareKind::Bolt {
                screw: d.connectors[connector].fastener().unwrap(),
                washer: None,
            },
            members: [1, 2],
            after,
            bench,
            displaced: 0,
            legs: vec![(up, 40.0)],
            engaged: 5.0,
            turning: 5.0,
            path: None,
        };
        let pose = |offset: [f64; 3], open: f64| crate::insertion::RigidWaypoint {
            offset,
            rotation: [0.0; 3],
            joints: [open, 0.0],
        };
        let order = InsertionOrder {
            order: vec![0, 1, 2, 3],
            withdrawals: vec![None, Some(up), Some(up), None],
            withdrawal_pre: vec![None; 4],
            subassemblies: vec![crate::insertion::Subassembly {
                members: vec![1, 2],
                axis: up,
            }],
            rigid_paths: std::collections::BTreeMap::from([(
                3,
                crate::insertion::RigidPath {
                    pivot: [55.0, 20.0, 2.0],
                    threaded_lead: false,
                    joints: vec![crate::insertion::PathJoint {
                        members: vec![1, 2],
                        connector: 0,
                        angular: true,
                        axis: up,
                        origin: [0.0; 3],
                    }],
                    poses: vec![
                        pose([0.0; 3], 0.0),
                        pose([0.0; 3], -1.0),
                        pose([60.0, 0.0, 0.0], -1.0),
                    ],
                },
            )]),
            hardware: vec![bolt(1, 3, true), bolt(2, 4, false)],
            ..Default::default()
        };
        let steps = instructions(&d, &graph, &solved, &order).steps;
        let mut there: Vec<Item> = Vec::new();
        for s in &steps {
            there.extend(s.brings.iter().map(|c| c.item));
            let moved = s.stages.iter().flatten().flat_map(|m| &m.items);
            for item in moved {
                assert!(there.contains(item), "{item:?} moves in {:?}", s.text);
            }
        }
        let swings = steps.iter().flat_map(|s| s.stages.iter().flatten());
        let swings: Vec<_> = (swings.filter(|m| m.from.is_none() && !m.way.is_empty()))
            .filter(|m| m.items.contains(&Item::Member(1)))
            .collect();
        assert!(!swings.is_empty(), "{steps:#?}");
        for m in swings {
            let wanted = [Item::Member(1), Item::Member(2), Item::Hardware(1)];
            assert_eq!(m.items, wanted);
        }
    }

    /// The secondary line of connector 0 for member `m` placed against `o`.
    fn also_line(src: &str, m: usize, o: usize) -> String {
        let d = design_of(src);
        let g = build_graph(&d);
        let names = crate::assembly::member_display_names(&d, &g);
        let name = |k: usize| names[k].clone();
        also(&d, &g, 0, m, o, &name)
    }

    /// A sleeve on a rod: `KIND(guide, carriage, 0mm, 60mm)`.
    const SLEEVE: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 80mm, datum_z());
    let sleeve = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let g = provide(rod.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 80mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    KIND(g, c, 0mm, 60mm);
    let demo = assembly(rod, sleeve);
    emit demo;
}
"#;

    /// A printed screw in a block: `screw(OPS)`.
    const SCREW: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), thread);
    screw(OPS);
    let demo = assembly(block, bolt);
    emit demo;
}
"#;

    // Value: protects=a secondary mounting line names each side of a slide / rail / screw by
    // its role; fails_when=`also` ignores which operand the placed part is, so a guide placed
    // after its carriage "now also slides on" it and a hole part placed after its screw is told
    // to turn itself "in"; why_new=only the pivot and rest lines branched on the operand;
    // seam=none; no_claim=that the insertion search ever places a guide after its carriage
    // (the line alone, kernel-free)
    #[test]
    fn a_secondary_line_names_each_side_of_a_slide_and_a_screw() {
        for kind in ["slide", "rail"] {
            let src = SLEEVE.replace("KIND", kind);
            assert_eq!(
                also_line(&src, 1, 0),
                "`sleeve` now also slides on `rod` (it travels from 0mm to 60mm)",
                "{kind}"
            );
            assert_eq!(
                also_line(&src, 0, 1),
                "`rod` is also the guide of `sleeve` (it travels from 0mm to 60mm)",
                "{kind}"
            );
        }
        // The hole part is the connector's first operand in either source order.
        for ops in ["hole, thread", "thread, hole"] {
            let src = SCREW.replace("OPS", ops);
            assert_eq!(
                also_line(&src, 1, 0),
                "`bolt` is also screwed into `block`: turn it in as well until it seats",
                "{ops}"
            );
            assert_eq!(
                also_line(&src, 0, 1),
                "`block` is also screwed onto the thread of `bolt`: turn it on as well until it seats",
                "{ops}"
            );
        }
    }

    // Value: protects=a step reference to a member of a pre-assembled group names the step
    // where the whole group goes in, not its line on the bench; fails_when=`\0p\0` resolves to
    // the member's own pre-assembly line ("nothing holds it until step 3" while the group is
    // still on the bench); why_new=no test placed a part before a group it mates with;
    // seam=none; no_claim=that the search ever orders such a part first (the lines alone,
    // kernel-free, on a hand-made order)
    #[test]
    fn a_reference_into_a_pre_assembled_group_names_its_insertion_step() {
        let src = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let marker = cylinder(1mm, 1mm, datum_z());
    let base = box(40mm, 40mm, 4mm);
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let plate = cut(move(box(20mm, 20mm, 8mm), 0mm, 0mm, 4mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), thread);
    screw(hole, thread);
    let cover = move(box(10mm, 10mm, 2mm), 20mm, 5mm, 4mm);
    glue(provide(plate.cover, Seat { d: 1mm }, move(marker, 20mm, 10mm, 8mm)),
         provide(cover.plate, Seat { d: 1mm }, move(marker, 20mm, 10mm, 8mm)));
    glue(provide(base.plate, Seat { d: 1mm }, move(marker, 10mm, 10mm, 4mm)),
         provide(plate.base, Seat { d: 1mm }, move(marker, 10mm, 10mm, 4mm)));
    emit assembly(base, cover, plate, bolt);
}
"#;
        let d = design_of(src);
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let up = Some([0.0, 0.0, 1.0]);
        let order = InsertionOrder {
            order: vec![0, 1, 2, 3],
            withdrawals: vec![None, up, up, up],
            withdrawal_pre: vec![None; 4],
            subassemblies: vec![crate::insertion::Subassembly {
                members: vec![2, 3],
                axis: [0.0, 0.0, 1.0],
            }],
            ..Default::default()
        };
        let text = instructions(&d, &g, &solved, &order).render();
        let lines: Vec<&str> = text.lines().collect();
        assert!(
            lines[2].starts_with("3. Pre-assemble `plate`, `bolt` on their own"),
            "{text}"
        );
        assert!(
            lines[4].starts_with("5. Insert the pre-assembled group (`plate` with 1 more part(s))"),
            "{text}"
        );
        assert!(
            lines[1].contains("`cover`") && lines[1].contains("nothing holds it until step 5."),
            "{text}"
        );
    }

    // Value: protects=the step that threads a unit names every part nothing in the unit fastens;
    // fails_when=a clamp that goes in LATER, glued to the plate and the carriage, counts: the plate
    // only turns on its pin on the way in and the instruction does not say to hold it;
    // why_new=every loose part of the tests stayed loose; seam=none; no_claim=that the search finds
    // this order (the lines alone, kernel-free, on a hand-made order)
    #[test]
    fn a_part_that_is_fastened_only_later_is_held_while_its_unit_is_threaded() {
        let src = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let path = point_path([(0mm, 0mm, 0mm), (60mm, 0mm, 0mm)], (0, 0, 1));
    let track = move(box(60mm, 10mm, 2mm), 0mm, -5mm, -4mm);
    let carriage = move(box(20mm, 10mm, 4mm), 20mm, -5mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, on_path(m, path, 30mm)), path, 20mm, 40mm);
    let plate = move(box(4mm, 4mm, 4mm), 28mm, -2mm, 4mm);
    pivot(provide(carriage.a, Seat { d: 1mm }, move(m, 30mm, 0mm, 4mm)), provide(plate.a, Seat { d: 1.2mm }, move(m, 30mm, 0mm, 4mm)));
    let clamp = move(box(4mm, 4mm, 4mm), 32mm, -2mm, 4mm);
    glue(provide(plate.c, Seat { d: 1mm }, move(m, 32mm, 0mm, 5mm)), provide(clamp.p, Seat { d: 1mm }, move(m, 32mm, 0mm, 5mm)));
    glue(provide(carriage.c, Seat { d: 1mm }, move(m, 34mm, 0mm, 4mm)), provide(clamp.c, Seat { d: 1mm }, move(m, 34mm, 0mm, 4mm)));
    emit assembly(track, carriage, plate, clamp);
}
"#;
        let d = design_of(src);
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let up = Some([0.0, 0.0, 1.0]);
        let mut order = InsertionOrder {
            order: vec![0, 1, 2, 3],
            withdrawals: vec![None, None, up, up],
            withdrawal_pre: vec![None; 4],
            subassemblies: vec![crate::insertion::Subassembly {
                members: vec![1, 2],
                axis: [0.0; 3],
            }],
            threadings: std::collections::BTreeMap::from([(
                1,
                crate::insertion::threading::Threading {
                    connector: 0,
                    entry: 0.0,
                    seat: 30.0,
                    clear: 30.0,
                    samples: 2,
                    with: Vec::new(),
                    along: vec![2],
                },
            )]),
            ..Default::default()
        };
        let text = instructions(&d, &g, &solved, &order).render();
        let lines: Vec<&str> = text.lines().collect();
        assert!(
            lines[3].starts_with("4. Thread `carriage` and `plate` as one unit onto its guide")
                && lines[3].ends_with(
                    " Keep `plate` in place on the way: nothing fastens it to the others."
                ),
            "{text}"
        );
        // The clamp a bought part that was on it: it does fasten the plate, and has to be there
        // before that goes on.
        order.threadings.values_mut().for_each(|t| t.with = vec![3]);
        let text = instructions(&d, &g, &solved, &order).render();
        let lines: Vec<&str> = text.lines().collect();
        assert!(
            lines[1].ends_with(
                "start with `carriage`. The way in was checked with `clamp` in place: put it there \
                 first (whether it goes in afterwards is not checked)."
            ) && lines[3].ends_with("to its seat at s = 30mm."),
            "{text}"
        );
    }

    /// The line that begins the unit of parts 1 and 2 of `src`, which is run onto its track with the
    /// bought part `bought` there, in the hand-made `order`.
    fn unit_begins(src: &str, order: &[usize], bought: usize) -> String {
        let d = design_of(src);
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let up = Some([0.0, 0.0, 1.0]);
        let withdrawals = (0..g.parts.len()).map(|m| up.filter(|_| (2..bought).contains(&m)));
        let order = InsertionOrder {
            order: order.to_vec(),
            withdrawals: withdrawals.collect(),
            withdrawal_pre: vec![None; g.parts.len()],
            subassemblies: vec![crate::insertion::Subassembly {
                members: vec![1, 2],
                axis: [0.0; 3],
            }],
            threadings: std::collections::BTreeMap::from([(
                1,
                crate::insertion::threading::Threading {
                    connector: 0,
                    entry: 0.0,
                    seat: 30.0,
                    clear: 30.0,
                    samples: 2,
                    with: vec![bought],
                    along: vec![2],
                },
            )]),
            ..Default::default()
        };
        let text = instructions(&d, &g, &solved, &order).render();
        let mut lines = text.lines();
        let first = lines.find(|l| l.contains("Pre-assemble")).map(String::from);
        first.unwrap_or_else(|| panic!("no unit in {text}"))
    }

    // Value: protects=the line that begins a unit says where a bought part is by what is there: one
    // that hangs on a part outside the unit names that only once it is in; fails_when=the first step
    // of the unit sends the reader to a part that comes later ("`tag` (on `post`)" before the post);
    // why_new=the bought parts of the tests hung on the unit; seam=a hand-made order (kernel-free, the
    // words alone); no_claim=that a real design reaches it
    #[test]
    fn a_bought_part_is_named_on_what_is_there_by_then() {
        let src = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let path = point_path([(0mm, 0mm, 0mm), (60mm, 0mm, 0mm)], (0, 0, 1));
    let track = move(box(60mm, 10mm, 2mm), 0mm, -5mm, -4mm);
    let carriage = move(box(20mm, 10mm, 4mm), 20mm, -5mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, on_path(m, path, 30mm)), path, 20mm, 40mm);
    let plate = move(box(4mm, 4mm, 4mm), 28mm, -2mm, 4mm);
    let a = move(m, 30mm, 0mm, 4mm);
    glue(provide(carriage.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1mm }, a));
    let post = move(box(4mm, 4mm, 20mm), 0mm, 8mm, -4mm);
    let b = move(m, 2mm, 6mm, -3mm);
    glue(provide(track.b, Seat { d: 1mm }, b), provide(post.b, Seat { d: 1mm }, b));
    let tag = reference(move(box(4mm, 4mm, 2mm), 0mm, 8mm, 16mm));
    let c = move(m, 2mm, 10mm, 16mm);
    glue(provide(post.c, Seat { d: 1mm }, c), provide(tag.c, Seat { d: 1mm }, c));
    emit assembly(track, carriage, plate, post, tag);
}
"#;
        let there = unit_begins(src, &[0, 3, 1, 2], 4);
        assert!(
            there.contains("checked with `tag` (on `post`) in place"),
            "{there}"
        );
        let later = unit_begins(src, &[0, 1, 2, 3], 4);
        assert!(later.contains("checked with `tag` in place"), "{later}");
    }

    // Value: protects=of two parts outside the unit that a bought one hangs on, the line that begins
    // the unit names the one that is in by then, whichever the design lists first; fails_when=the first
    // one listed is taken and its place not asked for ("`tag` (on `mast`)" before the mast); why_new=the
    // tag above hangs on one part (#75); seam=a hand-made order (kernel-free, the words alone);
    // no_claim=that a real design reaches it
    #[test]
    fn a_bought_part_on_two_others_is_named_on_the_one_that_is_in() {
        let src = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let path = point_path([(0mm, 0mm, 0mm), (60mm, 0mm, 0mm)], (0, 0, 1));
    let track = move(box(60mm, 10mm, 2mm), 0mm, -5mm, -4mm);
    let carriage = move(box(20mm, 10mm, 4mm), 20mm, -5mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, on_path(m, path, 30mm)), path, 20mm, 40mm);
    let plate = move(box(4mm, 4mm, 4mm), 28mm, -2mm, 4mm);
    let a = move(m, 30mm, 0mm, 4mm);
    glue(provide(carriage.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1mm }, a));
    let mast = move(box(4mm, 4mm, 20mm), 4mm, 8mm, -4mm);
    let post = move(box(4mm, 4mm, 20mm), 0mm, 8mm, -4mm);
    let b = move(m, 2mm, 6mm, -3mm);
    glue(provide(track.b, Seat { d: 1mm }, b), provide(post.b, Seat { d: 1mm }, b));
    let e = move(m, 6mm, 6mm, -3mm);
    glue(provide(track.e, Seat { d: 1mm }, e), provide(mast.e, Seat { d: 1mm }, e));
    let tag = reference(move(box(8mm, 4mm, 2mm), 0mm, 8mm, 16mm));
    let c = move(m, 2mm, 10mm, 16mm);
    glue(provide(post.c, Seat { d: 1mm }, c), provide(tag.c, Seat { d: 1mm }, c));
    let f = move(m, 6mm, 10mm, 16mm);
    glue(provide(mast.f, Seat { d: 1mm }, f), provide(tag.f, Seat { d: 1mm }, f));
    emit assembly(track, carriage, plate, mast, post, tag);
}
"#;
        for (order, named) in [
            ([0, 4, 1, 2, 3], "checked with `tag` (on `post`) in place"),
            ([0, 3, 1, 2, 4], "checked with `tag` (on `mast`) in place"),
            ([0, 1, 2, 3, 4], "checked with `tag` in place"),
        ] {
            let line = unit_begins(src, &order, 5);
            assert!(line.contains(named), "{order:?}: {line}");
        }
    }

    // Value: protects=a bolt between two bought parts that have steps of their own goes in where these stand:
    // aside, while a maneuver of the part under them is not undone; fails_when=what holds two references is
    // taken to be fixed to nothing, and its step puts it 3 mm under the hole it goes into; why_new=such a
    // bolt had no step; seam=a hand-made order (kernel-free, the motions alone); no_claim=that a search
    // finds that order
    #[test]
    fn a_bolt_between_two_bought_parts_goes_in_where_they_stand_aside() {
        let d = design_of(
            r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let base = box(40mm, 40mm, 4mm);
    let board = move(box(30mm, 30mm, 4mm), 5mm, 5mm, 4mm);
    let low = reference(move(box(20mm, 20mm, 6mm), 10mm, 10mm, 8mm));
    let high = reference(move(box(20mm, 20mm, 5mm), 10mm, 10mm, 14mm));
    let a = move(m, 20mm, 20mm, 4mm);
    rest(provide(base.a, Seat { d: 1mm }, a), provide(board.a, Seat { d: 1mm }, a));
    let b = move(m, 20mm, 20mm, 8mm);
    glue(provide(board.b, Seat { d: 1mm }, b), provide(low.b, Seat { d: 1mm }, b));
    let c = move(m, 20mm, 20mm, 14mm);
    bolt(provide(low.c, Seat { d: 3mm }, c), provide(high.c, Seat { d: 3mm }, c), cap_screw(M3, 8));
    emit assembly(base, board, low, high);
}
"#,
        );
        let g = build_graph(&d);
        let up = Some([0.0, 0.0, 1.0]);
        let screw = d.connectors[2].fastener().expect("a screw");
        let kind = crate::insertion::HardwareKind::Bolt {
            screw,
            washer: None,
        };
        let order = InsertionOrder {
            order: vec![0, 1, 2, 3],
            withdrawals: vec![None, up, up, up],
            withdrawal_pre: vec![None; 4],
            maneuvers: vec![crate::insertion::Maneuver {
                members: vec![1, 2, 3],
                axis: [0.0, 0.0, 1.0],
                distance: 3.0,
                after_removed: 0,
                connector: 0,
            }],
            hardware: vec![crate::insertion::HardwareStep {
                connector: 2,
                kind,
                members: [2, 3],
                after: 4,
                bench: false,
                displaced: 1,
                legs: vec![([0.0, 0.0, 1.0], 20.0)],
                engaged: 3.0,
                turning: 3.0,
                path: None,
            }],
            ..Default::default()
        };
        let solved = crate::assembly::solve(&d, &g);
        let steps = instructions(&d, &g, &solved, &order).steps;
        let ends = |item: Item| {
            let mut moves = steps.iter().flat_map(|s| s.stages.iter().flatten());
            let own = moves.find(|m| m.items.contains(&item)).expect("a move");
            own.way.last().expect("its way").pose.trans[2]
        };
        for item in [Item::Member(3), Item::Hardware(2)] {
            assert!((ends(item) - 3.0).abs() < 1e-9, "{item:?}: {}", ends(item));
        }
    }

    // Value: protects=a bought part comes with the first step that names it, not before what it is on,
    // once, and goes along with that; fails_when=the servo of a unit is in the air until the plate it
    // is on comes, is brought twice, or stays behind when the unit goes to the machine; why_new=it
    // was in no step; seam=a hand-made order (kernel-free); no_claim=that a real design reaches it
    #[test]
    fn a_bought_part_comes_with_what_it_is_on_and_goes_along() {
        let src = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let path = point_path([(0mm, 0mm, 0mm), (60mm, 0mm, 0mm)], (0, 0, 1));
    let track = move(box(60mm, 10mm, 2mm), 0mm, -5mm, -4mm);
    let carriage = move(box(20mm, 10mm, 4mm), 20mm, -5mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, on_path(m, path, 30mm)), path, 20mm, 40mm);
    let plate = move(box(4mm, 4mm, 4mm), 28mm, -2mm, 4mm);
    let a = move(m, 30mm, 0mm, 4mm);
    glue(provide(carriage.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1mm }, a));
    let servo = reference(move(box(4mm, 4mm, 2mm), 28mm, -2mm, 8mm));
    let b = move(m, 30mm, 0mm, 8mm);
    glue(provide(plate.b, Seat { d: 1mm }, b), provide(servo.b, Seat { d: 1mm }, b));
    let horn = move(box(2mm, 2mm, 2mm), 29mm, -1mm, 10mm);
    let c = move(m, 30mm, 0mm, 10mm);
    glue(provide(servo.c, Seat { d: 1mm }, c), provide(horn.c, Seat { d: 1mm }, c));
    emit assembly(track, carriage, plate, horn, servo);
}
"#;
        let d = design_of(src);
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let up = Some([0.0, 0.0, 1.0]);
        let order = InsertionOrder {
            order: vec![0, 1, 2, 3],
            withdrawals: vec![None, None, up, up, None],
            withdrawal_pre: vec![None; 5],
            subassemblies: vec![crate::insertion::Subassembly {
                members: vec![1, 2, 3],
                axis: [0.0; 3],
            }],
            threadings: std::collections::BTreeMap::from([(
                1,
                crate::insertion::threading::Threading {
                    connector: 0,
                    entry: 0.0,
                    seat: 30.0,
                    clear: 30.0,
                    samples: 2,
                    with: vec![4],
                    along: vec![2, 3, 4],
                },
            )]),
            ..Default::default()
        };
        let steps = instructions(&d, &g, &solved, &order).steps;
        let (servo, plate) = (Item::Member(4), Item::Member(2));
        let named = |what: &str| steps.iter().position(|s| s.text.contains(what)).unwrap();
        assert_eq!(named("`servo` (on `plate`) in place"), 1, "{steps:#?}");
        let comes: Vec<Vec<Item>> = (steps.iter())
            .map(|s| s.references.iter().map(|r| r.item).collect())
            .collect();
        let with_the_plate = named("Bond `plate` to `carriage`");
        let wanted = |i: usize| match i == with_the_plate {
            true => vec![servo],
            false => vec![],
        };
        assert_eq!(comes, (0..steps.len()).map(wanted).collect::<Vec<_>>());
        assert!(with_the_plate < named("Bond `horn` to `servo`"));
        let run = &steps[named("Thread `carriage`")];
        let mut moves = run.stages.iter().flatten();
        assert!(moves.any(|m| m.items.contains(&plate) && m.items.contains(&servo)));
    }

    // Value: protects=springs on one closing member are let go together: one release, at the last
    // part any of them waits for (the end of the order for a leaf that opens onto its rail stop),
    // whichever spring is declared first; fails_when=the first leaf decides for the others
    // ("Release the preload on `lid`" while the second leaf still pushes), a leaf keeps its own
    // release beside the coil's HOLD, a spring closed at once says "hold until the closure is
    // secured" beside a leaf that waits, or the opening onto the stop is lost; why_new=the
    // end-to-end tests run one declaration order of each design; seam=hand-made spring steps on a
    // hand-made order; no_claim=that a real design reaches each row (kernel-free, the lines alone)
    #[test]
    fn springs_on_one_closing_member_are_released_together() {
        use crate::spring_mount::{mark_holds, MountAction, SpringStep};
        let src = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let dot = cylinder(1mm, 1mm, datum_z());
    let base = box(40mm, 40mm, 4mm);
    let lid = box(20mm, 20mm, 4mm);
    let clamp = box(5mm, 5mm, 4mm);
    let cover = box(6mm, 6mm, 4mm);
    glue(provide(base.lid, Seat { d: 1mm }, dot), provide(lid.base, Seat { d: 1mm }, dot));
    glue(provide(base.clamp, Seat { d: 1mm }, dot), provide(clamp.base, Seat { d: 1mm }, dot));
    glue(provide(base.cover, Seat { d: 1mm }, dot), provide(cover.base, Seat { d: 1mm }, dot));
    emit assembly(base, lid, clamp, cover);
}
"#;
        let d = design_of(src);
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let up = Some([0.0, 0.0, 1.0]);
        let step = |(action, release_at_stop): (MountAction, Option<f64>), site| SpringStep {
            action,
            site,
            seat: 0,
            closer: 1,
            seat_origin: [0.0; 3],
            approach: [0.0, 0.0, -1.0],
            stroke: 2.0,
            peak_force: 1.0,
            hub_entry_angle: None,
            guide_entries: Vec::new(),
            release_at_stop,
            held_until: None,
        };
        let text = |steps: &[SpringStep], releases: &[(usize, usize)]| {
            let mut spring_steps = steps.to_vec();
            mark_holds(
                &mut spring_steps,
                &releases.iter().copied().collect(),
                &[0, 1, 2, 3],
            );
            let order = InsertionOrder {
                order: vec![0, 1, 2, 3],
                withdrawals: vec![None, up, up, up],
                withdrawal_pre: vec![None; 4],
                spring_steps,
                ..Default::default()
            };
            instructions(&d, &g, &solved, &order).render()
        };
        let (coil, leaf) = (MountAction::CompressPrintedCoil, MountAction::FlexLeaf);
        // (the two springs, the part that releases site 0, the last part, HOLD lines, opening)
        for (springs, releases, last, holds, opening) in [
            // a coil released by the clamp, the leaf secured at once or waiting for its stop
            ([(coil, None), (leaf, None)], &[(0, 2)][..], "clamp", 2, ""),
            ([(coil, None), (leaf, Some(0.0))], &[(0, 2)], "cover", 2, ""),
            // a coil secured at once beside a leaf that waits
            ([(coil, None), (leaf, Some(0.0))], &[], "cover", 2, ""),
            // two leaves (one line for both): secured at once and waiting, and both waiting
            ([(leaf, None), (leaf, Some(0.0))], &[], "cover", 1, ""),
            (
                [(leaf, Some(0.5)), (leaf, Some(0.5))],
                &[],
                "cover",
                1,
                " It opens 0.5 mm onto its verified stop.",
            ),
        ] {
            let steps = [step(springs[0], 0), step(springs[1], 1)];
            let swapped = [steps[1].clone(), steps[0].clone()];
            for steps in [steps, swapped] {
                let text = text(&steps, releases);
                let hold = format!("HOLD `lid` there until `{last}` is in (step ");
                assert_eq!(text.matches(&hold).count(), holds, "{text}");
                assert_eq!(
                    text.to_lowercase().matches("hold ").count(),
                    holds + 1,
                    "{text}"
                );
                assert_eq!(text.matches("elease the").count(), 1, "{text}");
                let (before, release) = text
                    .split_once(&format!("Release the hold on `lid`: with `{last}` in, "))
                    .unwrap();
                assert!(
                    before.contains(&format!("Bond `{last}` to `base`")),
                    "{text}"
                );
                assert!(
                    release
                        .lines()
                        .next()
                        .unwrap()
                        .ends_with(&format!("to cure first).{opening}")),
                    "{text}"
                );
            }
        }
        // A steel coil beside a coil that waits. (The search certifies no such mounting today; the
        // lines must be right without that.)
        let steel = MountAction::CompressCoil;
        for springs in [[steel, coil], [coil, steel]] {
            let waits = springs.iter().position(|&s| s == coil).unwrap();
            let steps = [step((springs[0], None), 0), step((springs[1], None), 1)];
            let text = text(&steps, &[(waits, 2)]);
            assert_eq!(
                text.matches("HOLD `lid` there until `clamp` is in (step ")
                    .count(),
                2,
                "{text}"
            );
            assert_eq!(text.matches("elease the").count(), 1, "{text}");
            assert!(
                text.contains("Release the hold on `lid`: with `clamp` in, "),
                "{text}"
            );
        }
        // A leaf alone on its closing member keeps its own words.
        let text = text(&[step((leaf, Some(0.5)), 0)], &[]);
        assert!(
            text.contains("Hold until the rail keeper is secured.")
                && text.contains("onto the verified stop (0.5 mm opening travel).")
                && !text.contains("HOLD"),
            "{text}"
        );
    }
}
