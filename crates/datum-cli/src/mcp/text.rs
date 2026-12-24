//! Geometry and source places in words. The agent may be unable to look at a picture, so
//! every answer must be enough to act on by itself.

use datum_view_proto::{
    read_from_file, BBox, Camera, ChainStep, ColorBy, Curve, Edge, Face, FreePlane, MeasureContext,
    MeasureKind, MeasuredEnd, Measurement, NodeRole, ParamChange, PickContext, PickScope,
    PickedNode, Scene, SectionPlane, SnapKind, SourceRef, Surface, ViewState,
};
use serde_json::{json, Value};

use super::apart;
use super::names::{edge_id, face_id, node_id};
use crate::serve::NotTaken;

/// A number as people write it: at most four decimals, no trailing zeros, never `-0`.
pub fn num(x: f64) -> String {
    let rounded = format!("{x:.4}");
    let short = rounded.trim_end_matches('0').trim_end_matches('.');
    match short {
        "0" | "-0" if x != 0.0 => format!("{x:.1e}"),
        "-0" => "0".to_string(),
        s => s.to_string(),
    }
}

pub fn vec3(v: [f64; 3]) -> String {
    // Kernel noise around zero is not worth reading in a position. Its boxes are 1e-7 wider
    // than what is in them.
    let v = v.map(|x| if x.abs() < 1e-6 { 0.0 } else { x });
    format!("({}, {}, {})", num(v[0]), num(v[1]), num(v[2]))
}

/// `+Z` for an axis-parallel direction.
fn axis_name(v: [f64; 3]) -> Option<&'static str> {
    const NAMES: [(&str, &str); 3] = [("+X", "-X"), ("+Y", "-Y"), ("+Z", "-Z")];
    (0..3)
        .find(|i| (0..3).all(|j| j == *i || v[j].abs() < 1e-6) && v[*i].abs() > 0.5)
        .map(|i| if v[i] > 0.0 { NAMES[i].0 } else { NAMES[i].1 })
}

/// A line has no sense: `Z`, not `+Z`.
fn axis_line(v: [f64; 3]) -> String {
    match axis_name(v) {
        Some(name) => format!("along {}", &name[1..]),
        None => format!("along {}", vec3(v)),
    }
}

pub fn bbox(b: &BBox) -> String {
    let size = [0, 1, 2].map(|i| b.max[i] - b.min[i]);
    format!(
        "{} x {} x {} mm, from {} to {}",
        num(size[0]),
        num(size[1]),
        num(size[2]),
        vec3(b.min),
        vec3(b.max)
    )
}

pub fn place(s: &SourceRef) -> String {
    format!("{}:{}", s.file, s.line)
}

fn place_and_excerpt(s: &SourceRef) -> String {
    format!("{}:{}:{}  `{}`", s.file, s.line, s.column, s.excerpt.trim())
}

pub fn surface(s: &Surface) -> String {
    let side = |internal: bool, inside: &str, outside: &str| {
        if internal { inside } else { outside }.to_string()
    };
    match s {
        Surface::Plane { origin, normal } => match axis_name(*normal) {
            Some(name) => {
                let i = (0..3).find(|i| normal[*i].abs() > 0.5).unwrap_or(0);
                format!(
                    "flat face facing {name} at {} = {}",
                    ["x", "y", "z"][i],
                    num(origin[i])
                )
            }
            None => format!(
                "flat face facing {} through {}",
                vec3(*normal),
                vec3(*origin)
            ),
        },
        Surface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => format!(
            "{} Ø{} mm, axis {} through {}",
            side(*internal, "bore wall", "round outside (cylinder)"),
            num(2.0 * radius),
            axis_line(*axis),
            vec3(*origin)
        ),
        Surface::Cone {
            origin,
            axis,
            radius,
            half_angle_deg,
            internal,
        } => format!(
            "{}, half angle {}°, Ø{} mm at {}, axis {}",
            side(*internal, "conical bore wall", "cone"),
            num(half_angle_deg.abs()),
            num(2.0 * radius),
            vec3(*origin),
            axis_line(*axis)
        ),
        Surface::Sphere {
            center,
            radius,
            internal,
        } => format!(
            "{} Ø{} mm, centre {}",
            side(*internal, "spherical hollow", "sphere"),
            num(2.0 * radius),
            vec3(*center)
        ),
        Surface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => format!(
            "torus (rounded edge of a circle), tube radius {} mm on a circle of radius {} mm, \
             centre {}, axis {}",
            num(*minor_radius),
            num(*major_radius),
            vec3(*center),
            axis_line(*axis)
        ),
        Surface::Other { name } => format!("{name} surface"),
    }
}

pub fn curve(c: &Curve, length: f64) -> String {
    match c {
        Curve::Line { direction } => format!(
            "straight edge {}, length {} mm",
            axis_line(*direction),
            num(length)
        ),
        Curve::Circle {
            center,
            axis,
            radius,
            full,
        } => format!(
            "{} Ø{} mm, centre {}, axis {}{}",
            if *full { "circle" } else { "arc of a circle" },
            num(2.0 * radius),
            vec3(*center),
            axis_line(*axis),
            if *full {
                String::new()
            } else {
                format!(", length {} mm", num(length))
            }
        ),
        Curve::Other { name } => format!("{name} curve, length {} mm", num(length)),
    }
}

pub fn face(f: &Face) -> String {
    format!(
        "{}, area {} mm², centre {}",
        surface(&f.surface),
        num(f.area),
        vec3(f.centroid)
    )
}

pub fn edge(e: &Edge) -> String {
    curve(&e.curve, e.length)
}

/// How a node came to be, innermost call first: `bolt_hole, called from plate.datum:88,
/// pass i = 2; ring, called from main.datum:12`.
pub fn chain(steps: &[ChainStep]) -> Option<String> {
    let mut out = String::new();
    for step in steps.iter().rev() {
        match step {
            ChainStep::Call { function, at } => {
                if !out.is_empty() {
                    out.push_str("; ");
                }
                out.push_str(&format!("{function}, called from {}", place(at)));
            }
            ChainStep::Loop {
                var,
                pass,
                value,
                at,
            } => {
                if !out.is_empty() {
                    out.push_str(", ");
                }
                match value {
                    Some(v) => out.push_str(&format!("pass {var} = {v}")),
                    None => out.push_str(&format!("pass {} over {var}", pass + 1)),
                }
                out.push_str(&format!(" of the loop at {}", place(at)));
            }
        }
    }
    (!out.is_empty()).then_some(out)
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

fn role(r: NodeRole) -> &'static str {
    match r {
        NodeRole::Group => "group",
        NodeRole::Part => "part",
        NodeRole::Feature => "construction step",
    }
}

/// `bore_hole`, or `drill (cylinder)` when the builder has another name.
fn titled(name: &str, kind: &str) -> String {
    if name == kind || kind.is_empty() {
        name.to_string()
    } else {
        format!("{name} ({kind})")
    }
}

/// One line that tells a node apart from others of its name.
pub fn node_line(scene: &Scene, node: u32) -> String {
    let id = node_id(node, scene.generation);
    let Some(n) = scene.nodes.get(node as usize) else {
        return id;
    };
    let mut line = format!("{id}  {} {}", role(n.role), titled(&n.name, &n.kind));
    if let Some(part) = scene.part_of(node).filter(|p| *p != node) {
        line.push_str(&format!(" in {}", scene.nodes[part as usize].name));
    }
    if let Some(copy) = n.copy {
        line.push_str(&format!(", copy {}", copy + 1));
    }
    if let Some(b) = &n.bbox {
        let centre = [0, 1, 2].map(|i| 0.5 * (b.min[i] + b.max[i]));
        line.push_str(&format!(", centre {}", vec3(centre)));
    }
    if let Some(s) = &n.source {
        line.push_str(&format!(", {}", place(s)));
    }
    if let Some(c) = chain(&n.chain) {
        line.push_str(&format!(", made by {c}"));
    }
    line
}

/// What the user selected, a line per fact. `now`: the build on screen.
pub fn pick(p: &PickContext, now: Option<u64>) -> String {
    let label = match p.scope {
        PickScope::Face => "the face",
        PickScope::Part | PickScope::Feature => "face under the cursor",
    };
    let mut lines = what(p, label);
    if let Some(at) = p.point {
        lines.push(format!("clicked at: {}", vec3(at)));
    }
    if let Some(a) = p.view.as_ref().and_then(|v| v.apart.as_deref()) {
        lines.push(format!("the user's view then: {}", apart::text(a)));
        lines.push(ASSEMBLED.to_string());
    }
    lines.push(format!("build: {}", build_age(p.generation, now)));
    lines.join("\n")
}

/// Of a click into a view with the parts apart.
const ASSEMBLED: &str = "\
    all positions here are those in the assembled design, not where the user saw them";

/// What lies at a point that was asked for.
pub fn found(p: &PickContext) -> String {
    let mut lines = what(p, "the face there");
    if let Some(at) = p.point {
        lines.push(format!("the point on it: {}", vec3(at)));
    }
    lines.join("\n")
}

const FROM_FILE: &str = "\
    from a file: datum did not build this body, so no source line belongs to a single face; the \
    line above is the one that reads the file";
const APPROXIMATE: &str = "\
    approximate: an operation without face history stands in between, so the step named here is \
    that operation, not necessarily the one that drew this face";

fn what(p: &PickContext, face_label: &str) -> Vec<String> {
    let mut lines = Vec::new();
    let part = p.path.iter().rev().find(|n| n.role == NodeRole::Part);
    if let Some(selected) = p.path.last() {
        let mut what = match p.scope {
            PickScope::Face => "one face of ".to_string(),
            PickScope::Part | PickScope::Feature => String::new(),
        };
        what.push_str(&format!(
            "{} {}",
            role(selected.role),
            titled(&selected.name, &selected.kind)
        ));
        if let Some(part) = part.filter(|q| !std::ptr::eq(*q, selected)) {
            what.push_str(&format!(", in part {}", part.name));
        }
        if let Some(copy) = selected.copy {
            what.push_str(&format!(", copy {} of a pattern or mirror", copy + 1));
        }
        lines.push(what);
        if p.path.len() > 1 {
            let names: Vec<&str> = p.path.iter().map(|n| n.name.as_str()).collect();
            lines.push(format!("breadcrumb: {}", names.join(" > ")));
        }
        match &selected.source {
            Some(s) => lines.push(format!("source: {}", place_and_excerpt(s))),
            None => lines.push(source_above(&p.path)),
        }
        if let Some(c) = chain(&selected.chain) {
            lines.push(format!("made by: {c}"));
        }
        if let Some(b) = &selected.bbox {
            lines.push(format!("size: {}", bbox(b)));
        }
    }
    if let Some(f) = &p.face {
        lines.push(format!("{face_label}: {}", face(f)));
        if !f.exact {
            let from_file = p.path.last().is_some_and(|n| read_from_file(&n.kind));
            lines.push(if from_file { FROM_FILE } else { APPROXIMATE }.to_string());
        }
    }
    lines
}

/// A purchased or generated body has no source line; the assembly that placed it has.
fn source_above(path: &[PickedNode]) -> String {
    match path.iter().rev().find_map(|n| n.source.as_ref()) {
        Some(s) => format!(
            "source: none of its own (a purchased or generated body); what holds it: {}",
            place_and_excerpt(s)
        ),
        None => "source: none (a purchased or generated body)".to_string(),
    }
}

pub fn build_age(generation: u64, now: Option<u64>) -> String {
    match now {
        _ if generation == 0 => "one of an earlier session, STALE: sizes and positions above may \
                                 have changed; go by the source line and the names"
            .to_string(),
        Some(now) if now != generation => format!(
            "{generation}, STALE: the scene is now build {now}, so sizes and positions above may \
             have changed; go by the source line and the names"
        ),
        Some(_) => format!("{generation} (the one on screen)"),
        None => format!("{generation}, STALE: no scene is on screen now"),
    }
}

/// Where the camera stands, in words.
pub fn looking(c: &Camera) -> String {
    let d = [0, 1, 2].map(|i| c.eye[i] - c.target[i]);
    let n = super::args::norm(d);
    if n.is_nan() || n <= 0.0 {
        return "an unknown direction".to_string();
    }
    const SIDES: [(usize, &str, &str); 3] = [
        (1, "behind", "the front"),
        (0, "the right", "the left"),
        (2, "above", "below"),
    ];
    let sides: Vec<&str> = SIDES
        .iter()
        .filter(|(i, ..)| (d[*i] / n).abs() > 0.2)
        .map(|(i, plus, minus)| if d[*i] > 0.0 { *plus } else { *minus })
        .collect();
    format!(
        "from {}, centred on {}, {} mm high",
        sides.join(" and "),
        vec3(c.target),
        num(c.height)
    )
}

/// `z = 4`.
pub fn plane(p: &SectionPlane) -> String {
    match axis_name(p.normal) {
        Some(_) => {
            let i = (0..3).find(|i| p.normal[*i].abs() > 0.5).unwrap_or(0);
            format!(
                "{} = {}",
                ["x", "y", "z"][i],
                num(p.offset * p.normal[i].signum())
            )
        }
        None => format!(
            "with normal {} at offset {} mm",
            vec3(p.normal),
            num(p.offset)
        ),
    }
}

/// A cut view: the plane, and the side that is gone.
pub fn cut(p: &SectionPlane) -> String {
    let side = axis_name(p.normal).unwrap_or("side the normal points to");
    format!("{} ({side} cut away)", plane(p))
}

/// What the user's 3D view shows.
pub fn view(v: &ViewState) -> String {
    let mut said = Vec::new();
    if let Some(c) = &v.camera {
        said.push(format!("seen {}", looking(c)));
    }
    if !v.hidden.is_empty() {
        said.push(format!("hidden: {}", v.hidden.join(", ")));
    }
    if let Some(s) = &v.section {
        said.push(format!("cut open at {}", cut(s)));
    }
    said.extend(v.apart.as_deref().map(apart::text));
    match v.color_by {
        ColorBy::Part => {}
        ColorBy::Feature => said.push("coloured by construction step".to_string()),
        ColorBy::Plain => said.push("in one colour".to_string()),
    }
    if said.is_empty() {
        "everything visible".to_string()
    } else {
        said.join("; ")
    }
}

/// Without the numbers that only the viewer understands.
pub fn view_json(v: &ViewState) -> Value {
    json!({
        "camera": v.camera,
        "hidden": v.hidden,
        "section": v.section,
        "color_by": v.color_by,
        "apart": v.apart.as_deref().map(|a| apart::json(a, v.generation)),
    })
}

pub fn measurement(m: &Measurement) -> String {
    let mut lines = Vec::new();
    if let Some(d) = m.distance {
        let mut line = format!("smallest distance: {} mm", num(d));
        if let Some([a, b]) = m.points {
            line.push_str(&format!(", from {} to {}", vec3(a), vec3(b)));
        }
        if let Some(delta) = m.delta {
            line.push_str(&format!(", so dx dy dz = {}", vec3(delta)));
        }
        lines.push(line);
    }
    let mut value = |label: &str, v: Option<f64>, unit: &str| {
        if let Some(v) = v {
            lines.push(format!("{label}: {}{unit}", num(v)));
        }
    };
    value("between the parallel planes", m.plane_distance, " mm");
    value("between the axes", m.axis_distance, " mm");
    value("angle", m.angle_deg, "°");
    value("diameter", m.diameter, " mm");
    value("length", m.length, " mm");
    value("area", m.area, " mm²");
    value("volume", m.volume, " mm³");
    if let Some([low, high]) = m.volume_between {
        lines.push(format!(
            "volume: between {} and {} mm³",
            num(low),
            num(high)
        ));
    }
    if m.volume_open {
        lines.push("volume: not measured, because solids may overlap".to_string());
    }
    if let Some(b) = &m.bbox {
        lines.push(format!("box: {}", bbox(b)));
    }
    if lines.is_empty() {
        "nothing can be measured here".to_string()
    } else {
        lines.join("\n")
    }
}

/// What a point of a measurement was caught by.
fn snapped(kind: SnapKind) -> &'static str {
    match kind {
        SnapKind::End => "at a corner",
        SnapKind::Intersection => "where two edges, or an edge and the cut, meet",
        SnapKind::Mid => "at the middle of an edge",
        SnapKind::Quad => "at the outermost point of a circle",
        SnapKind::Center => "at the centre of a circle",
        SnapKind::Perpendicular => "square from the point before",
        SnapKind::Tangent => "where a line from the point before touches a circle",
        SnapKind::Edge => "anywhere on an edge",
        SnapKind::Face => "anywhere on a face",
        SnapKind::Cut => "anywhere on a cut surface",
        SnapKind::Grid => "at a crossing of the user's grid",
        SnapKind::Free => "where the user pointed",
    }
}

fn free_plane(p: &FreePlane) -> String {
    let above = match p.height.abs() < 1e-6 {
        true => "on".to_string(),
        false => format!("{} mm above", num(p.height)),
    };
    format!(
        "{above} the construction plane \"{}\" through {}, normal {}",
        p.name,
        vec3(p.origin),
        axis_name(p.normal).map_or_else(|| vec3(p.normal), str::to_string)
    )
}

/// One end of a measurement, a line per fact.
fn measured_end(e: &MeasuredEnd) -> String {
    let mut first = e.name.clone();
    if let Some(at) = e.at {
        first.push_str(&format!(" at {}", vec3(at)));
    }
    if let Some(plane) = &e.plane {
        return format!("in {first}, {}", free_plane(plane));
    }
    if let Some(kind) = e.snap {
        first.push_str(&format!(", {}", snapped(kind)));
    }
    let mut lines = vec![first];
    if let Some(on) = &e.on {
        lines.push(indented(&what(on, "its face").join("\n"), "  "));
    }
    lines.join("\n")
}

/// Of its number: between two things the headline can be an angle, of one it can be an area.
fn unit(d: &MeasureContext) -> &'static str {
    [" mm²", "°"]
        .into_iter()
        .find(|u| d.shown.ends_with(u))
        .unwrap_or(" mm")
}

/// A measurement the user attached. The first line has the number.
pub fn measured(d: &MeasureContext, now: Option<u64>) -> String {
    let how = match d.kind {
        MeasureKind::Distance => "from point to point",
        MeasureKind::Path => "along the points below, added up",
        MeasureKind::Angle => "the angle at the second point",
        MeasureKind::Things => "of the things below",
    };
    let sure = match d.exact {
        true => "exact",
        false => "not exact: from the mesh, or pointed at by eye",
    };
    let mut lines = vec![format!("{}{}, {how} ({sure})", num(d.value), unit(d))];
    if let Some(delta) = d.delta() {
        lines.push(format!("dx dy dz = {} along X, Y, Z", vec3(delta)));
    }
    if d.kind == MeasureKind::Things {
        lines.push(measurement(&d.numbers));
    }
    let all = d.ends.len();
    for (i, e) in d.ends.iter().enumerate() {
        let which = match (d.kind, i) {
            (MeasureKind::Angle, 1) => "corner".to_string(),
            (MeasureKind::Angle | MeasureKind::Path, _) => format!("point {}", i + 1),
            _ if all == 1 => "what".to_string(),
            (_, 0) => "from".to_string(),
            _ => "to".to_string(),
        };
        lines.push(format!("{which}: {}", measured_end(e)));
    }
    lines.push(format!("build: {}", build_age(d.generation, now)));
    lines.join("\n")
}

// ---------------------------------------------------------------------------
// Values from the parameter panel
// ---------------------------------------------------------------------------

/// So many values are named in one sentence.
const NAMED: usize = 10;

fn named(mut all: Vec<String>) -> String {
    if all.len() > NAMED {
        let more = all.split_off(NAMED).len();
        all.push(format!("and {more} more"));
    }
    all.join("; ")
}

fn at(source: Option<&SourceRef>) -> String {
    source.map_or(String::new(), |s| format!(", {}", place(s)))
}

/// Values the user tries, each with what the source has.
fn beside_the_source(values: &[ParamChange]) -> String {
    let one = |c: &ParamChange| {
        let has = match (&c.from, &c.formula) {
            (Some(from), None) => format!("{from} in the source"),
            (Some(from), Some(f)) => format!("{from} in the source, from the formula `{f}`"),
            (None, Some(f)) => format!("the formula `{f}` in the source"),
            (None, None) => "nothing in the source sets it".to_string(),
        };
        format!("{} = {} ({has}{})", c.name, c.to, at(c.source.as_ref()))
    };
    named(values.iter().map(one).collect())
}

/// What an answer about build `build` begins with when that has other values than the source.
pub fn tried(build: u64, values: &[ParamChange]) -> Option<String> {
    (!values.is_empty()).then(|| {
        format!(
            "TRIED VALUES: build {build} was made with values the user is trying in the parameter \
             panel, not with the source's: {}.",
            beside_the_source(values)
        )
    })
}

/// Build `build` failed with these values, and only with them: `shown`, which is on screen, was made
/// from the same source, and the values it has are `shown_with`.
pub fn values_fail(
    build: u64,
    values: &[ParamChange],
    shown: u64,
    shown_with: &[ParamChange],
) -> String {
    let with: Vec<String> = (shown_with.iter())
        .map(|c| format!("{} = {}", c.name, c.to))
        .collect();
    let with = match with.is_empty() {
        true => "and without any such value".to_string(),
        false => format!("with {}", named(with)),
    };
    format!(
        "TRIED VALUES FAIL: build {build} failed with values the user is trying in the parameter \
         panel: {}. Build {shown}, which is still on screen, was made from the source as \
         it is now, {with}. So there is nothing to fix in the source.",
        beside_the_source(values)
    )
}

/// Build `build` failed with these values, and that may be their fault or the source's: it is
/// another one too since the build on screen, or there is none to compare it with.
pub fn values_may_fail(build: u64, values: &[ParamChange]) -> Option<String> {
    let tried = tried(build, values)?;
    Some(format!(
        "{tried} So it may be these values that fail and not your source: `datum check` looks at \
         the source alone."
    ))
}

/// What `show` says about values the user had sent and the source does not have.
pub fn not_taken(values: &[NotTaken]) -> Option<String> {
    let one = |v: &NotTaken| {
        let has = match &v.has {
            _ if v.gone => "the source has no parameter of that name now".to_string(),
            Some(has) => format!("the source has {has}"),
            None => "nothing in the source sets it".to_string(),
        };
        format!("{} = {} ({has}{})", v.name, v.wanted, at(v.source.as_ref()))
    };
    (!values.is_empty()).then(|| {
        format!(
            "NOT IN THE SOURCE: the user sent you {}. The viewer now shows what the source has. Put \
             their value there and call show again, or tell them why not.",
            named(values.iter().map(one).collect())
        )
    })
}

/// The values a message asks for, each with the place to write it.
pub fn wanted(values: &[ParamChange]) -> String {
    let one = |(i, c): (usize, &ParamChange)| {
        let mut line = format!("{}. {}: {}", i + 1, c.name, c.to);
        if let Some(from) = &c.from {
            line.push_str(&format!(" instead of {from}"));
        }
        let place = match &c.source {
            Some(s) => format!("set at {}", place_and_excerpt(s)),
            None => "the viewer does not know where it is set".to_string(),
        };
        let mut lines = vec![line, format!("   {place}")];
        if c.formula.is_some() {
            let follows =
                "that is a formula; with the value in its place it follows the others no more";
            lines.push(format!("   {follows}"));
        }
        lines.join("\n")
    };
    let all: Vec<String> = values.iter().enumerate().map(one).collect();
    all.join("\n")
}

// ---------------------------------------------------------------------------
// The same facts as data
// ---------------------------------------------------------------------------

pub fn values_json(values: &[ParamChange]) -> Value {
    let one = |c: &ParamChange| {
        json!({
            "name": c.name,
            "from": c.from,
            "to": c.to,
            "replaces_formula": c.formula,
            "source": c.source.as_ref().map(source_json),
        })
    };
    values.iter().map(one).collect()
}

pub fn not_taken_json(values: &[NotTaken]) -> Value {
    let one = |v: &NotTaken| {
        json!({
            "name": v.name,
            "wanted": v.wanted,
            "has": v.has,
            "gone": v.gone,
            "source": v.source.as_ref().map(source_json),
        })
    };
    values.iter().map(one).collect()
}

pub fn measured_json(d: &MeasureContext, now: Option<u64>) -> Value {
    json!({
        "kind": d.kind,
        "value": d.value,
        "unit": unit(d).trim(),
        "exact": d.exact,
        "delta": d.delta(),
        "numbers": d.numbers,
        "ends": d.ends.iter().map(|e| json!({
            "name": e.name,
            "snap": e.snap,
            "at": e.at,
            "on": e.on.as_ref().map(|p| pick_json(p, now)),
            "free_space_plane": e.plane,
        })).collect::<Vec<_>>(),
        "build": d.generation,
        "stale": now != Some(d.generation),
    })
}

pub fn source_json(s: &SourceRef) -> Value {
    json!({"file": s.file, "line": s.line, "column": s.column, "excerpt": s.excerpt})
}

pub fn face_json(f: &Face) -> Value {
    json!({
        "surface": f.surface,
        "area_mm2": f.area,
        "centroid": f.centroid,
        "bbox": f.bbox,
        "origin_exact": f.exact,
    })
}

pub fn pick_json(p: &PickContext, now: Option<u64>) -> Value {
    let selected = p.path.last();
    json!({
        "scope": p.scope,
        "selected": selected.map(|n| json!({"name": n.name, "kind": n.kind, "role": role(n.role)})),
        "part": p.path.iter().rev().find(|n| n.role == NodeRole::Part).map(|n| &n.name),
        "breadcrumb": p.path.iter().map(|n| &n.name).collect::<Vec<_>>(),
        "source": selected.and_then(|n| n.source.as_ref()).map(source_json),
        "made_by": selected.and_then(|n| chain(&n.chain)),
        "copy": selected.and_then(|n| n.copy),
        "bbox": selected.and_then(|n| n.bbox),
        "face": p.face.as_ref().map(face_json),
        "clicked_at": p.point,
        "apart": (p.view.as_ref())
            .and_then(|v| Some(apart::json(v.apart.as_deref()?, v.generation))),
        "build": p.generation,
        "stale": now != Some(p.generation),
    })
}

/// A face with its id and the ids of the edges around it: what `measure` takes next.
pub fn face_and_edges(scene: &Scene, face_index: u32) -> (String, Value) {
    let generation = scene.generation;
    let id = face_id(face_index, generation);
    const LISTED: usize = 12;
    let around: Vec<(u32, &Edge)> = (0u32..)
        .zip(&scene.edges)
        .filter(|(_, e)| e.count > 0 && e.faces.contains(&face_index))
        .collect();
    let mut lines = vec![format!("face id: {id}")];
    if !around.is_empty() {
        lines.push("its edges:".to_string());
    }
    for (i, e) in around.iter().take(LISTED) {
        lines.push(format!("  {}  {}", edge_id(*i, generation), edge(e)));
    }
    if around.len() > LISTED {
        lines.push(format!("  … and {} more", around.len() - LISTED));
    }
    let edges: Vec<Value> = around
        .iter()
        .take(LISTED)
        .map(|(i, e)| {
            json!({
                "id": edge_id(*i, generation),
                "curve": e.curve,
                "length_mm": e.length,
            })
        })
        .collect();
    (
        lines.join("\n"),
        json!({"id": id, "edges": edges, "edge_count": around.len()}),
    )
}

/// Every line of `text` moved right, so it reads as belonging to the line above.
pub fn indented(text: &str, by: &str) -> String {
    text.lines()
        .map(|l| format!("{by}{l}"))
        .collect::<Vec<_>>()
        .join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::sample;

    #[test]
    fn numbers_read_like_a_drawing() {
        assert_eq!(num(6.0), "6");
        assert_eq!(num(-0.0), "0");
        assert_eq!(num(12.34567), "12.3457");
        // Not "0": a gap of 4 nm is a gap.
        assert_eq!(num(0.000004), "4.0e-6");
        assert_eq!(vec3([1e-16, -2.5, 1000.0]), "(0, -2.5, 1000)");
        assert_eq!(vec3([-1.0000000000000001e-7, 14.0, 0.0]), "(0, 14, 0)");
        // Negative where it narrows along its axis.
        let cone = Surface::Cone {
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            radius: 8.0,
            half_angle_deg: -22.5,
            internal: false,
        };
        assert!(surface(&cone).contains("half angle 22.5°"));
    }

    #[test]
    fn a_pick_says_which_hole_and_where_it_is_written() {
        let said = pick(&sample::pick(), Some(5));
        assert_eq!(
            said,
            "construction step bore_hole, in part plate\n\
             breadcrumb: tower > plate > plate > bore_hole\n\
             source: plate.datum:42:12  `bore_hole(body, 6mm, axis)`\n\
             made by: bolt_hole, called from plate.datum:88, pass i = 1 of the loop at plate.datum:87\n\
             size: 6 x 6 x 8 mm, from (17, -3, 0) to (23, 3, 8)\n\
             face under the cursor: bore wall Ø6 mm, axis along Z through (20, 0, 0), area 150.7964 mm², centre (20, 0, 4)\n\
             clicked at: (23, 0, 5)\n\
             build: 5 (the one on screen)"
        );
    }

    #[test]
    fn a_pick_on_an_older_build_says_so() {
        let said = pick(&sample::pick(), Some(7));
        assert!(
            said.contains("build: 5, STALE: the scene is now build 7"),
            "{said}"
        );
        assert_eq!(pick_json(&sample::pick(), Some(7))["stale"], true);
        // The page is older than this server.
        let said = pick(
            &PickContext {
                generation: 0,
                ..sample::pick()
            },
            Some(5),
        );
        assert!(
            said.contains("build: one of an earlier session, STALE"),
            "{said}"
        );
        // Another design was opened and has not been built yet.
        let said = pick(&sample::pick(), None);
        assert!(
            said.contains("build: 5, STALE: no scene is on screen now"),
            "{said}"
        );
        assert_eq!(pick_json(&sample::pick(), None)["stale"], true);
        assert_eq!(pick_json(&sample::pick(), Some(5))["stale"], false);
    }

    /// Sending the agent to look for the line that drew a face of a bought part costs it a
    /// search that cannot end.
    #[test]
    fn a_face_of_an_imported_body_is_not_called_approximate() {
        let mut click = sample::pick();
        click.face.as_mut().unwrap().exact = false;
        assert!(pick(&click, Some(5)).contains("approximate: an operation"));
        click.path.last_mut().unwrap().kind = "import_assembly".into();
        let said = pick(&click, Some(5));
        assert!(
            said.contains("datum did not build this body") && !said.contains("approximate"),
            "{said}"
        );
    }

    #[test]
    fn a_measurement_names_both_places_and_what_they_lie_on() {
        let end = |name: &str, snap, at, plane| MeasuredEnd {
            name: name.into(),
            snap: Some(snap),
            at: Some(at),
            on: match plane {
                Some(_) => None,
                None => Some(PickContext {
                    point: None,
                    ..sample::pick()
                }),
            },
            plane,
        };
        let top = FreePlane {
            name: "Top".into(),
            origin: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            height: 8.0,
        };
        let mut d = MeasureContext {
            generation: 5,
            kind: MeasureKind::Distance,
            shown: "25.00 mm".into(),
            value: 25.0,
            exact: true,
            ends: vec![
                end(
                    "center of bore_hole",
                    SnapKind::Center,
                    [20.0, 0.0, 8.0],
                    None,
                ),
                end("free space", SnapKind::Grid, [35.0, 20.0, 8.0], Some(top)),
            ],
            line: vec![[20.0, 0.0, 8.0], [35.0, 20.0, 8.0]],
            numbers: Measurement {
                distance: Some(25.0),
                delta: Some([15.0, 20.0, 0.0]),
                ..Measurement::default()
            },
            view: None,
        };
        assert_eq!(
            measured(&d, Some(5)),
            "25 mm, from point to point (exact)\n\
             dx dy dz = (15, 20, 0) along X, Y, Z\n\
             from: center of bore_hole at (20, 0, 8), at the centre of a circle\n  \
             construction step bore_hole, in part plate\n  \
             breadcrumb: tower > plate > plate > bore_hole\n  \
             source: plate.datum:42:12  `bore_hole(body, 6mm, axis)`\n  \
             made by: bolt_hole, called from plate.datum:88, pass i = 1 of the loop at plate.datum:87\n  \
             size: 6 x 6 x 8 mm, from (17, -3, 0) to (23, 3, 8)\n  \
             its face: bore wall Ø6 mm, axis along Z through (20, 0, 0), area 150.7964 mm², centre (20, 0, 4)\n\
             to: in free space at (35, 20, 8), 8 mm above the construction plane \"Top\" through (0, 0, 0), normal +Z\n\
             build: 5 (the one on screen)"
        );
        // A volume that is known only between two bounds.
        let volume = Measurement {
            volume_between: Some([1750.0, 2100.0]),
            ..Measurement::default()
        };
        assert_eq!(measurement(&volume), "volume: between 1750 and 2100 mm³");
        // A point that is only as high as a corner lies on nothing.
        let level = MeasuredEnd {
            name: "level with corner of base, in free space".into(),
            snap: None,
            at: Some([35.0, 20.0, 12.0]),
            on: None,
            plane: None,
        };
        assert_eq!(
            measured_end(&level),
            "level with corner of base, in free space at (35, 20, 12)"
        );
        let data = measured_json(&d, Some(6));
        assert_eq!(data["ends"][0]["on"]["source"]["line"], 42);
        assert_eq!(data["ends"][1]["free_space_plane"]["height"], 8.0);
        assert_eq!(
            (&data["unit"], &data["stale"]),
            (&json!("mm"), &json!(true))
        );
        // Of two bores the number is that between their axes, and so is what is said beside it.
        let walls = MeasureContext {
            kind: MeasureKind::Things,
            numbers: Measurement {
                distance: Some(19.0),
                points: Some([[21.8, 2.4, 8.0], [33.2, 17.6, 8.0]]),
                delta: Some([11.4, 15.2, 0.0]),
                axis_distance: Some(25.0),
                ..Measurement::default()
            },
            ..d.clone()
        };
        let said = measured(&walls, Some(5));
        let beside = "25 mm, of the things below (exact)\ndx dy dz = (15, 20, 0) along X, Y, Z\n\
                      smallest distance: 19 mm, from (21.8, 2.4, 8) to (33.2, 17.6, 8), so dx dy \
                      dz = (11.4, 15.2, 0)\nbetween the axes: 25 mm";
        assert!(said.starts_with(beside), "{said}");
        let data = measured_json(&walls, Some(5));
        assert_eq!(data["delta"], json!([15.0, 20.0, 0.0]));
        d.kind = MeasureKind::Angle;
        (d.shown, d.value, d.exact) = ("53.13°".into(), 53.1301, false);
        let said = measured(&d, Some(5));
        assert!(
            said.starts_with("53.1301°, the angle at the second point (not exact"),
            "{said}"
        );
        assert!(said.contains("\ncorner: in free space"), "{said}");
    }

    fn change(name: &str, from: Option<&str>, formula: Option<&str>) -> ParamChange {
        ParamChange {
            name: name.into(),
            source: Some(SourceRef {
                file: "plate.datum".into(),
                line: 3,
                column: 21,
                excerpt: formula.unwrap_or("3mm").into(),
                ..SourceRef::default()
            }),
            from: from.map(str::to_string),
            to: "4mm".into(),
            formula: formula.map(str::to_string),
        }
    }

    // Value: protects=each kind of value is told so that the agent can act on it, also one that
    // nothing sets or whose formula cannot be worked out, and a long list stays readable;
    // fails_when=a missing old value reads like a value; why_new=new texts; seam=none;
    // no_claim=when they are said (cli_mcp.rs)
    #[test]
    fn values_are_told_with_what_the_source_has() {
        let all = [
            change("c.tb", Some("3mm"), None),
            change("p.h", None, Some("depth(w)")),
            ParamChange {
                source: None,
                ..change("w", None, None)
            },
        ];
        assert_eq!(
            tried(7, &all).unwrap(),
            "TRIED VALUES: build 7 was made with values the user is trying in the parameter panel, \
             not with the source's: c.tb = 4mm (3mm in the source, plate.datum:3); p.h = 4mm (the \
             formula `depth(w)` in the source, plate.datum:3); w = 4mm (nothing in the source sets \
             it)."
        );
        assert_eq!(
            wanted(&all),
            "1. c.tb: 4mm instead of 3mm\n   set at plate.datum:3:21  `3mm`\n\
             2. p.h: 4mm\n   set at plate.datum:3:21  `depth(w)`\n   that is a formula; with the \
             value in its place it follows the others no more\n\
             3. w: 4mm\n   the viewer does not know where it is set"
        );
        assert!(tried(7, &[]).is_none() && not_taken(&[]).is_none());
        let many = vec![change("c.tb", Some("3mm"), None); 14];
        let said = tried(7, &many).unwrap();
        assert_eq!(said.matches("c.tb = 4mm").count(), 10);
        assert!(said.ends_with("; and 4 more."), "{said}");
        let gone = NotTaken {
            name: "c.tb".into(),
            wanted: "4mm".into(),
            has: None,
            source: None,
            gone: true,
        };
        let said = not_taken(&[gone]).unwrap();
        let named = "you c.tb = 4mm (the source has no parameter of that name now).";
        assert!(said.contains(named), "{said}");
    }

    #[test]
    fn the_view_is_told_in_words() {
        let mut v = ViewState {
            camera: Some(Camera {
                eye: [100.0, -100.0, 80.0],
                target: [0.0; 3],
                up: [0.0, 0.0, 1.0],
                height: 90.0,
                perspective: false,
            }),
            hidden: vec!["lid".into()],
            section: Some(SectionPlane {
                normal: [0.0, 0.0, -1.0],
                offset: -4.0,
            }),
            ..ViewState::default()
        };
        assert_eq!(
            view(&v),
            "seen from the front and the right and above, centred on (0, 0, 0), 90 mm high; \
             hidden: lid; cut open at z = 4 (-Z cut away)"
        );
        v = ViewState::default();
        assert_eq!(view(&v), "everything visible");
    }
}
