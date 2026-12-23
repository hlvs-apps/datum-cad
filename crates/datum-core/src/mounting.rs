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
//! Kernel-free and deterministic: it only reads the order, the directions and the IR.

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::insertion::InsertionOrder;
use crate::ir::{ConnectorKind, Design, MechKind};

/// The mounting instructions, one line per step (step 1 places the ground).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mounting {
    pub steps: Vec<String>,
}

impl Mounting {
    /// Numbered lines (1-based).
    pub fn render(&self) -> String {
        let mut out = String::new();
        for (i, s) in self.steps.iter().enumerate() {
            out.push_str(&format!("{}. {}\n", i + 1, s));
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
    if let Some(pose) = &order.mounting_pose {
        return in_mounting_pose(design, graph, order, pose);
    }
    let names = crate::assembly::member_display_names(design, graph);
    // A named part shows its name beside its member name (LANGUAGE.md §7.5).
    let name = |m: usize| -> String {
        match (names.get(m), graph.parts.get(m)) {
            (Some(n), Some(p)) => crate::assembly::labelled(design, p.shape, n),
            (Some(n), None) => n.clone(),
            _ => format!("part #{m}"),
        }
    };
    let mut steps = Vec::new();
    let Some(&ground) = order.order.first() else {
        return Mounting { steps };
    };
    let hinges = crate::part_plan::hinge_prints(design, graph);
    if !hinges.is_empty() {
        let poses = crate::spring_pose::resolve_poses(design, graph, solved);
        let mut placed = std::collections::BTreeSet::new();
        for &member in &order.order {
            if placed.contains(&member) {
                continue;
            }
            let group = hinges
                .iter()
                .find(|h| [h.members.a, h.members.b].contains(&member));
            let (members, what, angle) = if let Some(group) = group {
                let (a, b) = (name(group.members.a), name(group.members.b));
                let q = poses
                    .general
                    .iter()
                    .find(|p| p.site == group.site)
                    .map(|p| p.length);
                (
                    vec![group.members.a, group.members.b],
                    format!("the single relaxed print containing `{a}` and `{b}`"),
                    q.filter(|q| q.abs() > 1e-8),
                )
            } else {
                (vec![member], format!("`{}`", name(member)), None)
            };
            let bend = angle.map(|q| {
                format!(
                    "Bend the living hinge to {}° in free space and hold it at that pose.",
                    fmt(q.to_degrees())
                )
            });
            if let Some(axis) = order.withdrawals.get(member).copied().flatten() {
                let direction = direction_words(axis.map(|x| -x));
                let mut mates = Vec::new();
                for e in &graph.edges {
                    let is_bond = design
                        .connectors
                        .get(e.connector)
                        .is_some_and(|c| c.kind == ConnectorKind::Glued);
                    if !is_bond {
                        continue;
                    }
                    if members.contains(&e.a) && placed.contains(&e.b) {
                        mates.push(name(e.b));
                    }
                    if members.contains(&e.b) && placed.contains(&e.a) {
                        mates.push(name(e.a));
                    }
                }
                mates.sort();
                mates.dedup();
                let mates = mates
                    .into_iter()
                    .map(|m| format!("`{m}`"))
                    .collect::<Vec<_>>()
                    .join(", ");
                if let Some(bend) = bend {
                    steps.push(format!("Set out {what}. {bend}"));
                    steps.push(format!("Insert the held print {direction}, then bond it to {mates} and let the adhesive cure."));
                } else {
                    steps.push(format!("Insert {what} {direction}, then bond it to {mates} and let the adhesive cure."));
                }
            } else {
                steps.push(format!("Place {what} (the base)."));
                steps.extend(bend);
            }
            placed.extend(members);
        }
        return Mounting { steps };
    }
    steps.push(format!("Place `{}` (the base).", name(ground)));
    let position: Vec<Option<usize>> = (0..graph.parts.len())
        .map(|m| order.order.iter().position(|&x| x == m))
        .collect();
    // Maneuvers (recorded in disassembly order): the undo of one that came after `k`
    // removals goes right after assembly position `r − k` (`r` parts besides the ground).
    let r = order.order.len().saturating_sub(1);
    let undo_after = |mv: &crate::insertion::Maneuver| r.saturating_sub(mv.after_removed);
    // A part's displacement while it goes in: every earlier maneuver of its cluster.
    let removal_index = |m: usize| position[m].map(|p| r - p);
    let displaced = |m: usize| -> Option<([f64; 3], usize)> {
        let ri = removal_index(m)?;
        let mut off = [0.0; 3];
        let mut last: Option<usize> = None;
        for mv in &order.maneuvers {
            if mv.members.contains(&m) && mv.after_removed <= ri {
                for k in 0..3 {
                    off[k] += mv.axis[k] * mv.distance;
                }
                last = Some(last.map_or(undo_after(mv), |l: usize| l.max(undo_after(mv))));
            }
        }
        let len = (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt();
        (len > 1e-6).then(|| (off, last.unwrap_or(0)))
    };
    // (assembly position, what the line is, text). A part's own line is `\0p\0` in a
    // reference to its step, a pre-assembled group going in `\0r + 1 + p\0` (`p` its last
    // member's position), and hardware `\02(r + 1) + k\0` (its number).
    let mut lines: Vec<(usize, LineKind, String)> = Vec::new();
    // The release lines of the carries' holds: (assembly position, text).
    let mut carry_releases: Vec<(usize, String)> = Vec::new();
    // A pre-assembled group's members (`InsertionOrder::subassemblies`): its index per member.
    let mut group_of: Vec<Option<usize>> = vec![None; graph.parts.len()];
    for (g, sub) in order.subassemblies.iter().enumerate() {
        for &m in &sub.members {
            if let Some(x) = group_of.get_mut(m) {
                *x = Some(g);
            }
        }
    }
    // Where a later partner `p` (an assembly position) comes in for a part outside its
    // group: a member of a pre-assembled group comes in with the whole group (when its last
    // member is done; the reference names that insertion line).
    let entry = |p: usize| -> (usize, usize) {
        let g = order
            .order
            .get(p)
            .and_then(|&x| group_of.get(x).copied().flatten());
        match g
            .and_then(|g| order.subassemblies.get(g))
            .and_then(|sub| sub.members.last())
            .and_then(|&last| position.get(last).copied().flatten())
        {
            Some(q) => (q, r + 1 + q),
            None => (p, p),
        }
    };
    // A carry's CARRIER GROUPS ([`crate::insertion::Carry::carrier_groups`]), each in its
    // pre-assembly order: a record from before carrier groups existed carries none, and then
    // every guide goes in on its own (a group of one).
    let carrier_groups = |c: &crate::insertion::Carry| -> Vec<Vec<usize>> {
        if c.carrier_groups.is_empty() {
            c.carriers.iter().map(|&g| vec![g]).collect()
        } else {
            c.carrier_groups.clone()
        }
    };
    // The HOME STROKE of a carry, appended to the line of the LAST part of its unit: the
    // closing member and its carrier groups pushed home together, what the guides are
    // fastened to on the way, and how long the hold lasts (with the release line it needs).
    let carry_home = |c: &crate::insertion::Carry,
                      d: &str,
                      step_idx: usize|
     -> (String, Option<(usize, String)>) {
        let stroke = fmt(c.stroke);
        let closer = name(c.closer);
        let springs: Vec<&crate::spring_mount::SpringStep> = order
            .spring_steps
            .iter()
            .filter(|s| s.closer == c.closer)
            .collect();
        let groups = carrier_groups(c);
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
        // Where the closer (or its pre-assembled group) begins.
        let first = group_of
            .get(c.closer)
            .copied()
            .flatten()
            .and_then(|g| order.subassemblies.get(g))
            .and_then(|sub| sub.members.first().copied())
            .unwrap_or(c.closer);
        let start = position.get(first).copied().flatten().unwrap_or(step_idx);
        for &g in groups.iter().flatten() {
            for e in graph.edges.iter().filter(|e| e.a == g || e.b == g) {
                let other = if e.a == g { e.b } else { e.a };
                if other == c.closer || groups.iter().flatten().any(|&x| x == other) {
                    continue;
                }
                let own_line = order.hardware.iter().any(|h| h.connector == e.connector);
                if !own_line
                    && position
                        .get(other)
                        .copied()
                        .flatten()
                        .is_some_and(|p| p < start)
                {
                    text.push_str(&format!(
                        " {}.",
                        also(design, graph, e.connector, g, other, &name)
                    ));
                }
            }
        }
        let release = match springs
            .iter()
            .find_map(|s| s.held_until)
            .and_then(|y| Some((y, entry(position.get(y).copied().flatten()?))))
        {
            Some((y, (at, until))) => {
                text.push_str(&format!(
                    " HOLD them there until `{}` is in (step \u{0}{until}\u{0}).",
                    name(y)
                ));
                Some((at, format!(
                    "Release the hold on `{closer}`: with `{}` in, its end stops take the push of its spring(s) (allow any adhesive joint carrying the push to cure first).",
                    name(y)
                )))
            }
            None => {
                text.push_str(
                    " Hold them there until they are secured (allow any adhesive joint \
                     carrying the push to cure).",
                );
                None
            }
        };
        (text, release)
    };
    let fastening = fastenings(design, graph, solved, order, &position, &name);
    // The first line of the hardware of connector `c`, when it goes in on its own.
    let fastened = |c: usize| fastening.iter().find(|f| f.connectors.contains(&c));
    // How a member goes to a placed one: `action`, but for what its hardware's own line says.
    let action = |c: usize, m: usize, o: usize| -> String {
        let kind = design.connectors.get(c).map(|k| k.kind);
        match (fastened(c), kind) {
            (Some(f), Some(ConnectorKind::PanelMount)) => {
                let (who, onto) = (name(m), name(o));
                let nut = if f.before_its_part {
                    ", into its nut, and tighten it"
                } else {
                    ""
                };
                let is_part = |e: &crate::assembly::AssemblyEdge| e.connector == c && e.b == m;
                if graph.edges.iter().any(is_part) {
                    format!("Mount `{who}` through `{onto}`{nut}")
                } else {
                    format!("Put `{who}` over `{onto}`{nut}")
                }
            }
            (Some(_), Some(_)) => format!("Place `{}` on `{}`", name(m), name(o)),
            _ => action(design, graph, c, m, o, &name),
        }
    };
    for (step_idx, &m) in order.order.iter().enumerate().skip(1) {
        let group = group_of.get(m).copied().flatten();
        // The connectors to parts already placed, and to parts that come later — inside a
        // pre-assembled group only to its own members (it joins the rest as one unit).
        let mut now: Vec<(usize, usize)> = Vec::new(); // (connector, other member)
                                                       // (when the later partner comes in, the step reference for it)
        let mut later: Vec<(usize, usize)> = Vec::new();
        for e in graph.edges.iter().filter(|e| e.a == m || e.b == m) {
            let other = if e.a == m { e.b } else { e.a };
            if group.is_some() && group_of.get(other).copied().flatten() != group {
                continue;
            }
            match position.get(other).copied().flatten() {
                Some(p) if p < step_idx => now.push((e.connector, other)),
                Some(p) if group.is_some() => later.push((p, p)),
                Some(p) => later.push(entry(p)),
                None => {}
            }
        }
        // A CARRY (`InsertionOrder::carries`): the closing member held one stroke short, its
        // guides in through it until their stops meet it, then all of them home together.
        if let Some(c) = order
            .carries
            .iter()
            .find(|c| group.is_none() && (c.closer == m || c.carriers.contains(&m)))
        {
            let d = order
                .withdrawals
                .get(m)
                .copied()
                .flatten()
                .map(|w| direction_words(w.map(|x| -x)))
                .unwrap_or_default();
            let groups = carrier_groups(c);
            let mut text = if m == c.closer {
                carry_closer_line(order, c, &format!("`{}`", name(c.closer)), &d, &name)
            } else {
                carry_guide_line(c, &format!("`{}`", name(m)), &d, &[m], &name)
            };
            if groups.last().and_then(|g| g.last()) == Some(&m) {
                let (home, release) = carry_home(c, &d, step_idx);
                text.push_str(&home);
                carry_releases.extend(release);
            }
            lines.push((step_idx, LineKind::Part, text));
            continue;
        }
        let sub = group.and_then(|g| order.subassemblies.get(g));
        if let Some(sub) = sub.filter(|sub| sub.members.first() == Some(&m)) {
            let who: Vec<String> = sub
                .members
                .iter()
                .map(|&x| format!("`{}`", name(x)))
                .collect();
            lines.push((
                step_idx,
                LineKind::Part,
                format!(
                    "Pre-assemble {} on their own (they go in together later): start with `{}`.",
                    who.join(", "),
                    name(m)
                ),
            ));
            continue;
        }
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
            .find(|s| s.closer == m && s.action == crate::spring_mount::MountAction::CompressCoil);
        let moving = match (dir, pre, spring) {
            (Some(d), _, Some(s)) => {
                let hold = if s.release_at_stop.is_some() {
                    "Maintain that hold through the remaining assembly steps.".to_owned()
                } else {
                    format!("Maintain that hold while securing `{}`.", name(m))
                };
                let mut during = Vec::new();
                for &(connector, entry) in &s.guide_entries {
                    if let Some(i) = now.iter().position(|&(c, _)| c == connector) {
                        let (c, other) = now.remove(i);
                        let text = action(c, m, other);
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
                        name(m),
                        s.site
                    )
                } else {
                    format!(
                        "Continue {d} until `{}` contacts spring #{}.",
                        name(m),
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
            let ConnectorKind::PathRail { joint } = design.connectors.get(th.connector)?.kind
            else {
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
        let is_dovetail = |c: usize| {
            design
                .connectors
                .get(c)
                .is_some_and(|k| matches!(k.kind, ConnectorKind::Dovetail { .. }))
        };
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
                    _ => action(c, m, o),
                };
                parts.push(format!("{text}{moving}."));
            } else if dovetail_onto == Some(o) && is_dovetail(c) {
                continue;
            } else if dovetail_onto.is_some()
                && design.connectors.get(c).is_some_and(|k| {
                    matches!(
                        k.kind,
                        ConnectorKind::Bolted { .. }
                            | ConnectorKind::BoltedWithWasher { .. }
                            | ConnectorKind::Screw { .. }
                    )
                })
            {
                let fix = if matches!(
                    design.connectors.get(c).map(|k| k.kind),
                    Some(ConnectorKind::Screw { .. })
                ) {
                    "screw"
                } else {
                    "bolt"
                };
                parts.push(format!(
                    "Then {fix} `{}` to `{}`: that holds the tail in its socket.",
                    name(m),
                    name(o)
                ));
            } else if fastened(c).is_none() {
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
        let loose = |(c, _): &(usize, usize)| {
            fastened(*c).filter(|f| !f.bench && !f.before_its_part && f.at > step_idx)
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
        if let Some((off, _)) = displaced(m) {
            let len = (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt();
            let u = [off[0] / len, off[1] / len, off[2] / len];
            parts.push(format!(
                "It goes in {} mm {} its final place (it is moved there in a later step).",
                fmt(len),
                offset_words(u)
            ));
        }
        lines.push((step_idx, LineKind::Part, parts.join(" ")));
        // (What is fastened on the bench is, before the group goes in.)
        lines.extend(
            fastening
                .iter()
                .filter(|f| f.bench && f.at == step_idx)
                .map(Fastening::line),
        );
        // The last member of a pre-assembled group: the whole group goes in.
        if let Some(sub) = sub.filter(|sub| sub.members.last() == Some(&m)) {
            let d = direction_words(sub.axis.map(|x| -x));
            let mut joins: Vec<(usize, usize, usize)> = Vec::new(); // (connector, member, other)
            for &x in &sub.members {
                for e in graph.edges.iter().filter(|e| e.a == x || e.b == x) {
                    let other = if e.a == x { e.b } else { e.a };
                    if group_of.get(other).copied().flatten() == group {
                        continue;
                    }
                    if fastened(e.connector).is_none()
                        && position
                            .get(other)
                            .copied()
                            .flatten()
                            .is_some_and(|p| p < step_idx)
                    {
                        joins.push((e.connector, x, other));
                    }
                }
            }
            joins.sort_by_key(|&(c, x, o)| (rank(design, c), c, x, o));
            let what = group_name(&sub.members, &name);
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
            let mut text = match (closer, carrier) {
                (Some(c), _) => carry_closer_line(order, c, &what, &d, &name),
                (None, Some(c)) => carry_guide_line(c, &what, &d, &sub.members, &name),
                (None, None) => sub
                    .members
                    .first()
                    .and_then(|b| order.rigid_paths.get(b))
                    .map_or_else(
                        || format!("Insert {what} as one unit, moving {d}."),
                        |path| rigid_path_line(&format!("{what} as one unit"), path, &name),
                    ),
            };
            if carrier.is_some()
                && graph.edges.iter().any(|e| {
                    sub.members.contains(&e.a)
                        && sub.members.contains(&e.b)
                        && design.connectors[e.connector].kind == ConnectorKind::Glued
                })
            {
                text.insert_str(0, "Allow the group's adhesive joints to cure. ");
            }
            match carrier {
                Some(c) => {
                    if carrier_groups(c).last() == Some(&sub.members) {
                        let (home, release) = carry_home(c, &d, step_idx);
                        text.push_str(&home);
                        carry_releases.extend(release);
                    }
                }
                None => {
                    for (c, x, o) in joins {
                        text.push_str(&format!(" {}.", also(design, graph, c, x, o, &name)));
                    }
                }
            }
            lines.push((step_idx, LineKind::Group, text));
        }
    }
    // (On the bench: what was not written with its part above.)
    for f in &fastening {
        let own = |l: &(usize, LineKind, String)| matches!(l.1, LineKind::Hardware { number, .. } if number == f.number);
        if !lines.iter().any(own) {
            lines.push(f.line());
        }
    }
    // The maneuvers' undo steps, last maneuver first at the same place.
    for (i, mv) in order.maneuvers.iter().enumerate().rev() {
        let at = undo_after(mv);
        let who: Vec<String> = mv
            .members
            .iter()
            .map(|&m| format!("`{}`", name(m)))
            .collect();
        let back = [-mv.axis[0], -mv.axis[1], -mv.axis[2]];
        let how = match design.connectors.get(mv.connector).map(|c| c.kind) {
            Some(ConnectorKind::Rest { .. }) => {
                let onto = graph
                    .edges
                    .iter()
                    .find(|e| e.connector == mv.connector)
                    .map(|e| format!("`{}`", name(e.a)))
                    .unwrap_or_default();
                format!(" until it rests on {onto}")
            }
            Some(ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }) => {
                " along its guides".into()
            }
            _ => String::new(),
        };
        lines.push((
            at,
            LineKind::Undo(i),
            format!(
                "Move {} together {} mm {}{how}.",
                who.join(", "),
                fmt(mv.distance),
                direction_words(back)
            ),
        ));
    }
    // Stable order: by assembly position; a part's line before an undo at the same place, and
    // hardware between the undo steps it went in between.
    let last = order.maneuvers.len();
    lines.sort_by_key(|(p, kind, _)| {
        let step = match *kind {
            LineKind::Part | LineKind::Group => 0,
            LineKind::Hardware { displaced, .. } => 2 * (last - displaced.min(last)),
            LineKind::Undo(i) => 2 * (last - i) - 1,
        };
        (*p, step)
    });
    let line_kind: Vec<LineKind> = lines.iter().map(|l| l.1).collect();
    let mut indexed: Vec<_> = lines
        .into_iter()
        .enumerate()
        .map(|(i, (p, _, t))| (p, 1, Some(i), t))
        .collect();
    indexed.extend(carry_releases.into_iter().map(|(p, t)| (p, 2, None, t)));
    let mut released = std::collections::BTreeSet::new();
    let mut leaf_closures = std::collections::BTreeSet::new();
    for spring in &order.spring_steps {
        let Some(at) = position.get(spring.closer).copied().flatten() else {
            continue;
        };
        // A carried closing member's springs are in its carry's lines.
        if order.carries.iter().any(|c| c.closer == spring.closer) {
            continue;
        }
        use crate::spring_mount::MountAction;
        let direction = direction_words(spring.approach);
        let stroke = fmt(spring.stroke);
        let force = fmt(spring.peak_force);
        let seat = name(spring.seat);
        let closer = name(spring.closer);
        let site = spring.site;
        let general = match spring.action {
            MountAction::CompressCoil => None,
            MountAction::FlexLeaf => {
                if !leaf_closures.insert(spring.closer) {
                    continue;
                }
                let hold = if let Some(travel) = spring.release_at_stop {
                    indexed.push((order.order.len(), 2, None, format!(
                        "After the keeper is secured, release the preload on `{closer}` onto the verified stop ({} mm opening travel).",
                        fmt(travel)
                    )));
                    "Hold until the rail keeper is secured."
                } else {
                    indexed.push((at, 2, None, format!(
                        "Release the preload on `{closer}` after it is secured and any adhesive carrying preload has cured."
                    )));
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
                            name(s.seat),
                            fmt(s.stroke),
                            fmt(s.peak_force),
                        )
                    })
                    .collect::<Vec<_>>()
                    .join(" and ");
                Some(format!(
                    "Bring `{closer}` in {direction} to preload {preloads}. {hold}"
                ))
            }
            MountAction::CompressPrintedCoil
            | MountAction::CompressDisc
            | MountAction::CompressWave => Some(match spring
                .held_until
                .and_then(|y| Some((y, entry(position.get(y).copied().flatten()?))))
            {
                Some((y, (at, until))) => {
                    // A HELD closing member: the release waits for the part that takes the
                    // push (once per closing member and part) and for any adhesive joint
                    // that carries it to cure.
                    if released.insert((spring.closer, y)) {
                        indexed.push((at, 2, None, format!(
                            "Release the hold on `{closer}`: with `{}` in, its end stops take the push of its spring(s) (allow any adhesive joint carrying the push to cure first).",
                            name(y)
                        )));
                    }
                    format!(
                        "Seat spring #{site} on `{seat}`, moving {direction}. During installation of `{closer}`, compress it {stroke} mm with up to {force} N and HOLD `{closer}` there until `{}` is in (step \u{0}{until}\u{0}).",
                        name(y)
                    )
                }
                None => format!(
                    "Seat spring #{site} on `{seat}`, moving {direction}. During installation of `{closer}`, compress it {stroke} mm with up to {force} N and hold until the closure is secured."
                ),
            }),
            MountAction::SqueezeRing => Some(format!(
                "Stretch O-ring #{site} onto the inner wall of the groove in `{seat}`, moving {direction}. Install `{closer}` axially and squeeze the ring by {stroke} mm."
            )),
            MountAction::HookOn => Some(format!(
                "Stretch spring #{site} by {stroke} mm with up to {force} N. Slide both hooks onto the pins, moving {direction}, and fit keeper `{closer}` before releasing the hold."
            )),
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
                Some(format!(
                    "{entry} {winding} Maintain the hold until the retainers are in place."
                ))
            }
        };
        if let Some(text) = general {
            indexed.push((at, 0, None, text));
            continue;
        }
        let [x, y, z] = spring.seat_origin.map(fmt);
        indexed.push((at, 0, None, format!(
            "Seat the relaxed spring #{} on `{}` at ({x}, {y}, {z}) mm, moving {}. Hold it on the seat until `{}` makes contact.",
            spring.site, name(spring.seat), direction_words(spring.approach), name(spring.closer)
        )));
        if let Some(travel) = spring.release_at_stop {
            indexed.push((order.order.len(), 2, None, format!(
                "After the fixed joints have cured, release the preload hold on spring #{} onto the verified rail end stop ({} mm opening travel).",
                spring.site, fmt(travel)
            )));
        } else {
            indexed.push((at, 2, None, format!(
            "Release the preload hold on spring #{} after `{}` is secured (allow any adhesive joint carrying preload to cure).",
            spring.site, name(spring.closer)
            )));
        }
    }
    indexed.sort_by_key(|(p, phase, i, _)| (*p, *phase, *i));
    // The final step number of each part's line (the ground is step 1).
    // A pre-assembled group's insertion line is numbered at `r + 1 + p`.
    let mut number: Vec<usize> = vec![0; 2 * order.order.len() + fastening.len()];
    for (k, (p, _, i, _)) in indexed.iter().enumerate() {
        let slot = match i.and_then(|i| line_kind.get(i)) {
            Some(LineKind::Part) => Some(*p),
            Some(LineKind::Group) => Some(r + 1 + *p),
            Some(LineKind::Hardware { number, .. }) => Some(*number),
            _ => None,
        };
        if let Some(n) = slot.and_then(|slot| number.get_mut(slot)) {
            *n = k + 2;
        }
    }
    for (_, _, _, t) in indexed {
        let mut out = String::new();
        let mut parts = t.split('\u{0}');
        if let Some(first) = parts.next() {
            out.push_str(first);
        }
        let mut is_ref = true;
        for piece in parts {
            if is_ref {
                let p: usize = piece.parse().unwrap_or(0);
                out.push_str(&number.get(p).copied().unwrap_or(p + 1).to_string());
            } else {
                out.push_str(piece);
            }
            is_ref = !is_ref;
        }
        steps.push(out);
    }
    Mounting { steps }
}

/// The instructions of a deliverable put together in another pose than the emitted one: the
/// steps of that pose (another emitted pose's are listed with it), then the motion from there.
fn in_mounting_pose(
    design: &Design,
    graph: &AssemblyGraph,
    order: &InsertionOrder,
    pose: &crate::mounting_pose::MountingPose,
) -> Mounting {
    let names = crate::assembly::member_display_names(design, graph);
    let member = match (names.get(pose.member), graph.parts.get(pose.member)) {
        (Some(n), Some(p)) => crate::assembly::labelled(design, p.shape, n),
        _ => format!("part #{}", pose.member),
    };
    let mut steps = match pose.emitted {
        Some(number) => vec![format!(
            "Put the parts together as emitted pose #{number}: it is the same machine, and its \
             mounting instructions are the verified ones."
        )],
        None => {
            let back = crate::mounting_pose::set_back(design, pose.joint, pose.at);
            let solved = crate::assembly::solve(&back, graph);
            let order = InsertionOrder {
                mounting_pose: None,
                ..order.clone()
            };
            instructions(&back, graph, &solved, &order).steps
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
    steps.push(line);
    Mounting { steps }
}

/// The line bringing a carry's closing member (`what`: the closer or its pre-assembled
/// group) in, moving `d`, one stroke short of its place with its coils relaxed under it.
fn carry_closer_line(
    order: &InsertionOrder,
    c: &crate::insertion::Carry,
    what: &str,
    d: &str,
    name: &dyn Fn(usize) -> String,
) -> String {
    let relaxed: Vec<String> = order
        .spring_steps
        .iter()
        .filter(|s| s.closer == c.closer)
        .map(|s| format!("#{} on `{}`", s.site, name(s.seat)))
        .collect();
    let between = if what == format!("`{}`", name(c.closer)) {
        "it".to_string()
    } else {
        format!("`{}`", name(c.closer))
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
/// in, [`crate::insertion::Carry::carrier_groups`]) pushed in through the closing member and
/// the relaxed coils of the `members` that guide one, until its stops meet the closer.
fn carry_guide_line(
    c: &crate::insertion::Carry,
    what: &str,
    d: &str,
    members: &[usize],
    name: &dyn Fn(usize) -> String,
) -> String {
    let closer = name(c.closer);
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

/// What a line of the mounting instructions is, for its place and its step number.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LineKind {
    /// A part's own line.
    Part,
    /// A pre-assembled group going in as one unit.
    Group,
    /// Bolts or a panel nut ([`Fastening`]).
    Hardware { number: usize, displaced: usize },
    /// The undoing of a maneuver (its number).
    Undo(usize),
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
    text: String,
}

impl Fastening {
    fn line(&self) -> (usize, LineKind, String) {
        let kind = LineKind::Hardware {
            number: self.number,
            // (On the bench: with its part, before the group goes in and anything is moved.)
            displaced: if self.bench {
                usize::MAX
            } else {
                self.displaced
            },
        };
        (self.at, kind, self.text.clone())
    }
}

/// The hardware of `order` in its lines.
fn fastenings(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    order: &InsertionOrder,
    position: &[Option<usize>],
    name: &impl Fn(usize) -> String,
) -> Vec<Fastening> {
    use crate::insertion::HardwareKind;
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
            let in_before = |m: usize| {
                position
                    .get(m)
                    .copied()
                    .flatten()
                    .is_some_and(|p| p < step.after)
            };
            let number = 2 * order.order.len() + k;
            let mut before_its_part = false;
            let mut text = match step.kind {
                HardwareKind::Bolt { screw, washer } => {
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
                                let [x, y, z] = crate::assembly::world_interface_frame(
                                    design,
                                    graph,
                                    solved,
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
                    let nut = crate::assembly_export::panel_nut_sites(design, graph)
                        .iter()
                        .find(|s| s.connector == step.connector)
                        .map(|s| crate::assembly_export::panel_nut_name(design, graph, s))
                        .unwrap_or_default();
                    let moving = match step.path {
                        None => format!(", moving {way}"),
                        Some(_) => String::new(),
                    };
                    match position.get(step.members[1]).copied().flatten() {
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
                text.push_str(&rigid_path_line("it", path, name));
            }
            Some(Fastening {
                connectors: together.iter().map(|s| s.connector).collect(),
                at: step.after.saturating_sub(1),
                number,
                displaced: step.displaced,
                bench: step.bench,
                before_its_part,
                text,
            })
        })
        .collect()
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
                path: None,
            }],
            ..Default::default()
        };
        let steps = instructions(&d, &graph, &solved, &order).steps;
        let at = |what: &str| {
            steps
                .iter()
                .position(|s| s.contains(what))
                .unwrap_or_else(|| panic!("no `{what}`: {steps:#?}"))
        };
        assert!(
            at("Put in 1 x ISO 4762 M3x8") < at("the pre-assembled group"),
            "{steps:#?}"
        );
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
}
