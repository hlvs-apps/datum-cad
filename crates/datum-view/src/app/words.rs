//! Numbers, places and states in plain words.

use datum_view_proto::{AgentLink, BBox, ChainStep, MessageState, NodeRole, SourceRef, Surface};

use super::{theme, Esc};

/// A length or other number: at least two decimals, a third only where it says something.
pub fn num(v: f64) -> String {
    if !v.is_finite() {
        return "?".into();
    }
    let text = if v != 0.0 && v.abs() < 0.01 {
        format!("{v:.4}")
    } else {
        format!("{v:.3}")
    };
    let mut text = text.as_str();
    while text.ends_with('0') && text.len() - text.find('.').unwrap_or(0) > 3 {
        text = &text[..text.len() - 1];
    }
    // -0.00 reads like a mistake.
    if text.trim_matches(['-', '0', '.']).is_empty() {
        text = text.trim_start_matches('-');
    }
    text.into()
}

pub fn mm(v: f64) -> String {
    format!("{} mm", num(v))
}

pub fn deg(v: f64) -> String {
    format!("{}°", num(v))
}

/// Keys that work right now, as they are printed on the keyboard of this computer: a Mac has ⌥
/// for Alt, and a browser in full screen may keep Esc for itself. Fingers tap, a mouse clicks.
pub fn keys(ui: &egui::Ui, text: &str) -> String {
    let mut text = text.to_owned();
    if theme::fingers(ui.ctx()) {
        text = text.replace("Click", "Tap").replace("click", "tap");
    }
    if Esc::now(ui.ctx()) == Esc::EndsFullScreen {
        text = text.replace("Esc", "Backspace");
    }
    if ui.ctx().os().is_mac() {
        text = text.replace("Alt", "⌥").replace("Backspace", "Backspace ⌫");
    }
    text
}

/// Big numbers in groups of three: `1 204 553`.
pub fn count(n: u64) -> String {
    let digits = n.to_string();
    let mut out = String::new();
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i).is_multiple_of(3) {
            out.push(' ');
        }
        out.push(c);
    }
    out
}

/// `1 error`, `3 errors`.
pub fn some(n: usize, what: &str) -> String {
    format!(
        "{} {what}{}",
        count(n as u64),
        if n == 1 { "" } else { "s" }
    )
}

/// `1 reply`, `3 replies`.
pub fn replies(n: usize) -> String {
    match n {
        1 => "1 reply".to_owned(),
        n => format!("{} replies", count(n as u64)),
    }
}

pub fn seconds(s: f64) -> String {
    // Rounded before it is split, or there are 60 s beside the minutes.
    let whole = s.round();
    if s < 10.0 {
        format!("{s:.1} s")
    } else if whole < 120.0 {
        format!("{whole} s")
    } else {
        format!("{} min {:02} s", (whole / 60.0).floor(), whole % 60.0)
    }
}

/// A value as it is typed, `62.5mm`, the way people write it: `62.5 mm`, `90°`.
pub fn value(typed: &str) -> String {
    let number = |c: char| c.is_ascii_digit() || matches!(c, '.' | '-' | '+');
    let unit = typed.find(|c| !number(c)).unwrap_or(typed.len());
    match typed.split_at(unit) {
        (number, "") => number.to_owned(),
        (number, "deg") => format!("{number}°"),
        (number, unit) => format!("{number} {}", unit.trim()),
    }
}

/// How long something has been going on, for a line that counts: whole seconds.
pub fn so_far(s: f64) -> String {
    seconds(s.floor()).replace(".0", "")
}

/// `build 12`, if it is one of this server's.
pub fn build(generation: u64) -> String {
    match generation {
        0 => "an earlier session".to_owned(),
        n => format!("build {n}"),
    }
}

/// `kopf.datum:42`.
pub fn place(at: &SourceRef) -> String {
    format!("{}:{}", at.file, at.line)
}

/// `+X`, `-Z`, or the three numbers.
pub fn direction(d: [f64; 3]) -> String {
    for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
        if d[i].abs() > 1.0 - 1e-9 {
            return format!("{}{name}", if d[i] > 0.0 { "+" } else { "-" });
        }
    }
    format!("({})", d.map(|v| format!("{v:.3}")).join(", "))
}

/// An axis has no sign: `X`, or the three numbers.
pub fn axis(d: [f64; 3]) -> String {
    direction(d).trim_start_matches(['+', '-']).to_string()
}

pub fn point(p: [f64; 3]) -> String {
    p.map(num).join(", ")
}

pub fn size(b: &BBox) -> String {
    let s: [f64; 3] = std::array::from_fn(|i| b.max[i] - b.min[i]);
    format!("{} mm", s.map(num).join(" × "))
}

pub fn role(role: NodeRole) -> &'static str {
    match role {
        NodeRole::Group => "group",
        NodeRole::Part => "part",
        NodeRole::Feature => "step",
    }
}

/// What a face is, as a title.
pub fn surface_name(s: &Surface) -> String {
    match s {
        Surface::Plane { .. } => "Flat face".into(),
        Surface::Cylinder { internal: true, .. } => "Bore wall".into(),
        Surface::Cylinder { .. } => "Round outside".into(),
        Surface::Cone { internal: true, .. } => "Countersink (inner cone)".into(),
        Surface::Cone { .. } => "Cone".into(),
        Surface::Sphere { internal: true, .. } => "Hollow sphere".into(),
        Surface::Sphere { .. } => "Sphere".into(),
        Surface::Torus { .. } => "Rounding (torus)".into(),
        Surface::Other { name } => format!("Free surface ({name})"),
    }
}

/// The exact facts of a surface, as label and value.
pub fn surface_facts(s: &Surface) -> Vec<(&'static str, String)> {
    match s {
        Surface::Plane { origin, normal } => {
            let mut facts = vec![("Points to", direction(*normal))];
            if let Some(i) = (0..3).find(|i| normal[*i].abs() > 1.0 - 1e-9) {
                facts.push((["At X", "At Y", "At Z"][i], mm(origin[i])));
            }
            facts
        }
        Surface::Cylinder {
            axis: a, radius, ..
        } => vec![
            ("Diameter", mm(2.0 * radius)),
            ("Radius", mm(*radius)),
            ("Axis along", axis(*a)),
        ],
        Surface::Cone {
            axis: a,
            half_angle_deg,
            ..
        } => vec![
            ("Opening angle", deg(2.0 * half_angle_deg.abs())),
            ("Axis along", axis(*a)),
        ],
        Surface::Sphere { radius, .. } => vec![("Diameter", mm(2.0 * radius))],
        Surface::Torus {
            axis: a,
            major_radius,
            minor_radius,
            ..
        } => vec![
            ("Radius", mm(*minor_radius)),
            ("Around radius", mm(*major_radius)),
            ("Axis along", axis(*a)),
        ],
        Surface::Other { .. } => vec![],
    }
}

/// One step of the way that led to a builder call, as the agent reads it too: a call names the
/// function that was called, for "called from line 30" alone reads as if it were about line 30.
pub fn chain_step(step: &ChainStep) -> String {
    match step {
        ChainStep::Call { function, at } => format!("{function}, called from {}", place(at)),
        ChainStep::Loop {
            var,
            value: Some(v),
            at,
            ..
        } => format!("pass {var} = {v} of the loop at {}", place(at)),
        ChainStep::Loop { var, pass, at, .. } => {
            format!("pass {} over {var} of the loop at {}", pass + 1, place(at))
        }
    }
}

/// `i = 2`: the innermost loop pass, which tells copies made by one line apart.
pub fn pass(steps: &[ChainStep]) -> Option<String> {
    steps.iter().rev().find_map(|s| match s {
        ChainStep::Loop {
            var,
            value: Some(v),
            ..
        } => Some(format!("{var} = {v}")),
        ChainStep::Loop { pass, .. } => Some(format!("pass {}", pass + 1)),
        ChainStep::Call { .. } => None,
    })
}

/// The whole way, nearest first: `bore_row, called from kopf.datum:88, pass i = 2 of the loop
/// at kopf.datum:87; rig, called from kopf.datum:12`.
pub fn chain(steps: &[ChainStep]) -> String {
    let mut out = String::new();
    for step in steps.iter().rev() {
        if !out.is_empty() {
            out += match step {
                ChainStep::Call { .. } => "; ",
                ChainStep::Loop { .. } => ", ",
            };
        }
        out += &chain_step(step);
    }
    out
}

/// What "copy reference" puts on the clipboard: `kopf.datum:42 bore_hole`, with the way there
/// when there is one, since the line alone would name all passes at once.
pub fn reference(name: &str, source: Option<&SourceRef>, steps: &[ChainStep]) -> String {
    let mut out = match source {
        Some(at) => format!("{} {name}", place(at)),
        None => name.to_string(),
    };
    if !steps.is_empty() {
        out = format!("{out} ({})", chain(steps));
    }
    out
}

/// `None` where there is nothing to say.
pub fn agent_link(link: AgentLink) -> Option<(&'static str, &'static str)> {
    Some(match link {
        AgentLink::Push => (
            "Agent gets messages at once",
            "What you send is pushed straight into the agent's session.",
        ),
        AgentLink::Polling => (
            "Agent is waiting for messages",
            "The agent is asking for messages right now and will get yours at once.",
        ),
        AgentLink::NotListening => (
            "Agent is not listening",
            "The agent is busy or has not asked for messages. What you send waits in a queue \
             until it looks.",
        ),
        AgentLink::Ended => (
            "Agent session ended",
            "Nobody reads messages any more. You can still look at the model.",
        ),
        AgentLink::Absent => return None,
    })
}

pub fn message_state(state: MessageState, link: Option<AgentLink>) -> &'static str {
    match (state, link) {
        (MessageState::Queued, Some(AgentLink::Ended)) => "not read, the agent session ended",
        (MessageState::Queued, Some(AgentLink::Push | AgentLink::Polling)) => "on its way",
        (MessageState::Queued, _) => "queued, the agent is not listening",
        (MessageState::Delivered, _) => "the agent has it",
        (MessageState::Answered, _) => "answered",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_read_like_on_a_drawing() {
        for (v, text) in [
            (12.5, "12.50"),
            (12.3456, "12.346"),
            (0.0, "0.00"),
            (-1e-9, "0.00"),
            (0.0034, "0.0034"),
            (-3.0, "-3.00"),
            (f64::NAN, "?"),
        ] {
            assert_eq!(num(v), text);
        }
        assert_eq!(count(1204553), "1 204 553");
        for (typed, text) in [
            ("62.5mm", "62.5 mm"),
            ("-90deg", "-90°"),
            ("4", "4"),
            ("12 mm²", "12 mm²"),
        ] {
            assert_eq!(value(typed), text);
        }
        assert_eq!(seconds(75.4), "75 s");
        assert_eq!(seconds(125.0), "2 min 05 s");
        assert_eq!(seconds(119.6), "2 min 00 s");
        assert_eq!(seconds(179.7), "3 min 00 s");
    }

    /// The sign says which way along its axis a cone narrows, and the axis is shown without one.
    #[test]
    fn a_cone_that_narrows_along_its_axis_has_no_negative_angle() {
        for half_angle_deg in [-22.5, 22.5] {
            let cone = Surface::Cone {
                origin: [0.0; 3],
                axis: [0.0, 0.0, 1.0],
                radius: 8.0,
                half_angle_deg,
                internal: false,
            };
            assert_eq!(surface_facts(&cone)[0].1, "45.00°");
            assert_eq!(cone.short(), "cone 22.5°");
        }
    }

    #[test]
    fn the_way_to_a_step_reads_nearest_first() {
        let at = |line| SourceRef {
            file: "kopf.datum".into(),
            line,
            ..Default::default()
        };
        let steps = [
            ChainStep::Loop {
                var: "i".into(),
                pass: 2,
                value: Some("2".into()),
                at: at(87),
            },
            ChainStep::Call {
                function: "bore_row".into(),
                at: at(88),
            },
        ];
        let way = "bore_row, called from kopf.datum:88, pass i = 2 of the loop at kopf.datum:87";
        assert_eq!(chain(&steps), way);
        let outer = ChainStep::Call {
            function: "rig".into(),
            at: at(12),
        };
        assert_eq!(
            chain(&[&[outer], &steps[..]].concat()),
            format!("{way}; rig, called from kopf.datum:12")
        );
        assert_eq!(
            reference("bore_hole", Some(&at(42)), &[]),
            "kopf.datum:42 bore_hole"
        );
        assert_eq!(
            reference("bore_hole", Some(&at(42)), &steps),
            format!("kopf.datum:42 bore_hole ({way})")
        );
    }
}
