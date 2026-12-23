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
    let mut lines: Vec<(usize, String)> = Vec::new(); // (assembly position, text)
                                                      // What each line is: a part's own line (`\0p\0` refers to its step), a pre-assembled
                                                      // group going in (`\0r + 1 + p\0` refers to it, `p` its last member's position), or
                                                      // another line.
    let mut line_kind: Vec<LineKind> = Vec::new();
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
                if position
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
                Some((at, release_line(order, c.closer, y, &name)))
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
    for (step_idx, &m) in order.order.iter().enumerate().skip(1) {
        let group = group_of.get(m).copied().flatten();
        // The connectors to parts already placed, and to parts that come later — inside a
        // pre-assembled group only to its own members (it joins the rest as one unit).
        let mut now: Vec<(usize, usize)> = Vec::new(); // (connector, other member)
                                                       // (when the later partner comes in, the step reference for it)
        let mut later: Vec<(usize, usize)> = Vec::new();
        // The bought parts that are on a threaded unit before its own parts go on.
        let bought: &[usize] = group
            .and_then(|g| order.subassemblies.get(g)?.members.first())
            .and_then(|base| order.threadings.get(base))
            .map_or(&[], |th| &th.with);
        for e in graph.edges.iter().filter(|e| e.a == m || e.b == m) {
            let other = if e.a == m { e.b } else { e.a };
            if bought.contains(&other) {
                // (`attach` is no step: it only says where a bought part is. One that does not fix
                // the two to each other may lead to a bought part on what stands.)
                let kind = design.connectors[e.connector].kind;
                if kind != ConnectorKind::Attach && crate::retention::is_rigid(kind) {
                    now.push((e.connector, other));
                }
                continue;
            }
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
            lines.push((step_idx, text));
            line_kind.push(LineKind::Part);
            continue;
        }
        let sub = group.and_then(|g| order.subassemblies.get(g));
        if let Some(sub) = sub.filter(|sub| sub.members.first() == Some(&m)) {
            let who: Vec<String> = sub
                .members
                .iter()
                .map(|&x| format!("`{}`", name(x)))
                .collect();
            // One that hangs on another part belongs there, not on this one.
            let env = |k: usize| crate::insertion::environment(design, graph.parts[k].shape);
            let bought = |k: usize| {
                let holds = crate::insertion::threading::holders(design, graph, &env, k);
                let all = sub.members.iter().copied().chain(0..holds.len());
                match all.into_iter().find(|&p| holds[p]) {
                    Some(p) if p != m => format!("`{}` (on `{}`)", name(k), name(p)),
                    _ => format!("`{}`", name(k)),
                }
            };
            lines.push((
                step_idx,
                format!(
                    "Pre-assemble {} on their own (they go in together later): start with `{}`.{}",
                    who.join(", "),
                    name(m),
                    put_on_first(order.threadings.get(&m), &bought)
                ),
            ));
            line_kind.push(LineKind::Part);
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
                        let text = action(design, graph, c, m, other, &name);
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
        // A carriage threaded in along its path from an open end, or its track over it.
        let threaded = order.threadings.get(&m);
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
                let threading = threaded.filter(|th| th.connector == c);
                parts.push(
                    threading
                        .and_then(|th| threading_line(design, graph, th, &[m], &name))
                        .map(|line| line + &put_on_first(threading, &|k| format!("`{}`", name(k))))
                        .unwrap_or_else(|| {
                            format!("{}{moving}.", action(design, graph, c, m, o, &name))
                        }),
                );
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
            } else {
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
        if let Some((off, _)) = displaced(m) {
            let len = (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt();
            let u = [off[0] / len, off[1] / len, off[2] / len];
            parts.push(format!(
                "It goes in {} mm {} its final place (it is moved there in a later step).",
                fmt(len),
                offset_words(u)
            ));
        }
        lines.push((step_idx, parts.join(" ")));
        line_kind.push(LineKind::Part);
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
                    if position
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
            // Threaded onto its path as one (or its track over the carriage), led by its base.
            let threaded = sub.members.first().and_then(|b| order.threadings.get(b));
            joins.retain(|j| threaded.is_none_or(|th| th.connector != j.0));
            let threading =
                threaded.and_then(|th| threading_line(design, graph, th, &sub.members, &name));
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
                (None, None) => threading.clone().unwrap_or_else(|| {
                    sub.members
                        .first()
                        .and_then(|b| order.rigid_paths.get(b))
                        .map_or_else(
                            || format!("Insert {what} as one unit, moving {d}."),
                            |path| rigid_path_line(&format!("{what} as one unit"), path, &name),
                        )
                }),
            };
            if (carrier.is_some() || threading.is_some())
                && graph.edges.iter().any(|e| {
                    let on = |k: usize| sub.members.contains(&k) || bought.contains(&k);
                    on(e.a)
                        && on(e.b)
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
            lines.push((step_idx, text));
            line_kind.push(LineKind::Group);
        }
    }
    // The maneuvers' undo steps, last maneuver first at the same place.
    for mv in order.maneuvers.iter().rev() {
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
            format!(
                "Move {} together {} mm {}{how}.",
                who.join(", "),
                fmt(mv.distance),
                direction_words(back)
            ),
        ));
    }
    // Stable order: by assembly position; a part's line before an undo at the same place.
    let mut indexed: Vec<_> = lines
        .into_iter()
        .enumerate()
        .map(|(i, (p, t))| (p, 1, Some(i), t))
        .collect();
    indexed.extend(carry_releases.into_iter().map(|(p, t)| (p, 2, None, t)));
    // The held closing members whose release line is written: one per member, at the end of
    // its hold (`SpringStep::held_until`, the same on all its spring steps).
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
        // A HELD closing member: the release waits for the last part that takes the push, and
        // for any adhesive joint that carries it to cure.
        let held = spring
            .held_until
            .and_then(|y| Some((y, entry(position.get(y).copied().flatten()?))));
        if let Some((y, (at, _))) = held {
            if released.insert(spring.closer) {
                indexed.push((at, 2, None, release_line(order, spring.closer, y, &name)));
            }
        }
        let hold = held.map(|(y, (_, until))| {
            format!(
                "HOLD `{closer}` there until `{}` is in (step \u{0}{until}\u{0})",
                name(y)
            )
        });
        // (for a steel coil held together with the closing member's other springs)
        let shared = hold
            .as_ref()
            .map(|hold| format!(" {hold}."))
            .unwrap_or_default();
        let general = match spring.action {
            MountAction::CompressCoil => None,
            MountAction::FlexLeaf => {
                if !leaf_closures.insert(spring.closer) {
                    continue;
                }
                let hold = if let Some(hold) = hold {
                    // Held together with the closing member's other springs: one release.
                    format!("{hold}.")
                } else if let Some(travel) = spring.release_at_stop {
                    indexed.push((order.order.len(), 2, None, format!(
                        "After the keeper is secured, release the preload on `{closer}` onto the verified stop ({} mm opening travel).",
                        fmt(travel)
                    )));
                    "Hold until the rail keeper is secured.".to_owned()
                } else {
                    indexed.push((at, 2, None, format!(
                        "Release the preload on `{closer}` after it is secured and any adhesive carrying preload has cured."
                    )));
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
            | MountAction::CompressWave => Some(format!(
                "Seat spring #{site} on `{seat}`, moving {direction}. During installation of `{closer}`, compress it {stroke} mm with up to {force} N and {}.",
                hold.as_deref().unwrap_or("hold until the closure is secured")
            )),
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
            "Seat the relaxed spring #{} on `{}` at ({x}, {y}, {z}) mm, moving {}. Hold it on the seat until `{}` makes contact.{shared}",
            spring.site, name(spring.seat), direction_words(spring.approach), name(spring.closer)
        )));
        if held.is_some() {
            continue;
        }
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
    let mut number: Vec<usize> = vec![0; 2 * order.order.len()];
    for (k, (p, _, i, _)) in indexed.iter().enumerate() {
        let slot = match i.and_then(|i| line_kind.get(i)) {
            Some(LineKind::Part) => Some(*p),
            Some(LineKind::Group) => Some(r + 1 + *p),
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

/// The step that ends the hold of closing member `closer`: `last` is the last part to come in
/// of all that take the push of its springs — its end stops, or what fastens it, them or a
/// spring's first seat (`crate::spring_mount::SpringStep::held_until`). A closing member short
/// of its rail stop opens onto it then (`crate::spring_mount::SpringStep::release_at_stop`).
fn release_line(
    order: &InsertionOrder,
    closer: usize,
    last: usize,
    name: &dyn Fn(usize) -> String,
) -> String {
    let opening = order
        .spring_steps
        .iter()
        .filter(|s| s.closer == closer)
        .filter_map(|s| s.release_at_stop)
        .fold(0.0, f64::max);
    let mut line = format!(
        "Release the hold on `{}`: with `{}` in, everything that takes the push of its spring(s) is in place (allow any adhesive joint carrying the push to cure first).",
        name(closer),
        name(last)
    );
    if opening > 0.0 {
        line.push_str(&format!(
            " It opens {} mm onto its verified stop.",
            fmt(opening)
        ));
    }
    line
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

/// The line of `members` threaded in as one (`th`, its arc lengths the carriage's in the track): the
/// first one is the carriage run along its path from an open end, or the track over it.
fn threading_line(
    design: &Design,
    graph: &AssemblyGraph,
    th: &crate::insertion::threading::Threading,
    members: &[usize],
    name: &dyn Fn(usize) -> String,
) -> Option<String> {
    let e = graph.edges.iter().find(|e| e.connector == th.connector)?;
    let ConnectorKind::PathRail { joint } = design.connectors.get(th.connector)?.kind else {
        return None;
    };
    let (track, carriage) = (name(e.a), name(e.b));
    let end = if th.entry <= 0.0 { "start" } else { "end" };
    let (entry, seat) = (fmt(th.entry), fmt(th.seat));
    let range = range_words(design, joint);
    let travels = range.trim_start_matches("it ");
    let names: Vec<String> = members.iter().map(|&m| format!("`{}`", name(m))).collect();
    let (what, it) = match names.as_slice() {
        [one] => (one.clone(), "it".to_string()),
        _ => (
            format!("{} as one unit", and_list(&names)),
            format!("`{carriage}`"),
        ),
    };
    let mut line = if members.first() == Some(&e.a) {
        format!(
            "Thread {what} over `{carriage}` as its track (`{carriage}` {travels}), the {end} of its \
             path (s = {entry}mm) first, until `{carriage}` is at its seat at s = {seat}mm."
        )
    } else {
        format!(
            "Thread {what} onto its guide on `{track}` ({it} {travels}), in at the {end} of its path \
             (s = {entry}mm) and along the path to its seat at s = {seat}mm."
        )
    };
    // What only lies, turns or slides on the others stays where it is by hand, also where a part
    // that goes in later fastens it (environment geometry on them may).
    let here: Vec<bool> = (0..graph.parts.len())
        .map(|k| members.contains(&k) || th.with.contains(&k))
        .collect();
    let fixed = crate::retention::rigid_clusters_present(design, graph, &here);
    let loose: Vec<String> = members
        .iter()
        .zip(names)
        .filter(|(&m, _)| fixed.get(m) != members.first().and_then(|&b| fixed.get(b)))
        .map(|(_, n)| n)
        .collect();
    if !loose.is_empty() {
        line.push_str(&format!(
            " Keep {} in place on the way: nothing fastens {} to the others.",
            and_list(&loose),
            if loose.len() == 1 { "it" } else { "them" }
        ));
    }
    Some(line)
}

/// The sentence that says which environment geometry was in on a threading: it follows the step, or
/// the line that begins the unit that is threaded (its parts may go onto a bought one). `shown`:
/// how such a part is named there.
fn put_on_first(
    th: Option<&crate::insertion::threading::Threading>,
    shown: &dyn Fn(usize) -> String,
) -> String {
    let with: Vec<String> = th
        .into_iter()
        .flat_map(|th| &th.with)
        .map(|&k| shown(k))
        .collect();
    let (it, goes) = match with.len() {
        0 => return String::new(),
        1 => ("it", "it goes"),
        _ => ("them", "they go"),
    };
    format!(
        " The way in was checked with {} in place: put {it} there first (whether {goes} in \
         afterwards is not checked).",
        and_list(&with)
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

/// What a line of the mounting instructions is, for its step number.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LineKind {
    /// A part's own line.
    Part,
    /// A pre-assembled group going in as one unit.
    Group,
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
                    samples: 2,
                    with: Vec::new(),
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
