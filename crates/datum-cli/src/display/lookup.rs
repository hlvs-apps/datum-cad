//! `datum lookup <design> --at x,y,z`: what lies at a point, in words and as JSON.

use datum_core::geom::GeometryResult;
use datum_view_proto::{read_from_file, ChainStep, Face, Found, NodeRole, SourceRef, Surface};
use serde::Serialize;

use super::query::Exact;
use super::source::LEFT_OUT;
use crate::inspect::{f4, p3};

/// A point closer to a face than this (mm) is on it.
const ON_IT: f64 = 1e-4;

/// What `--json` prints.
#[derive(Serialize)]
pub(crate) struct Report {
    pub point: [f64; 3],
    /// The part whose material the point is in; absent on a surface and in the open.
    pub inside: Option<String>,
    /// The nearest face, then others exactly as near (a point on an edge lies on two).
    pub found: Vec<Found>,
}

pub(crate) fn report(exact: &mut Exact, point: [f64; 3]) -> GeometryResult<Report> {
    let found = exact.lookup(point)?;
    let on_it = found.first().is_some_and(|f| f.distance <= ON_IT);
    let inside = if on_it { None } else { exact.inside(point)? };
    Ok(Report {
        point,
        inside: inside.map(|n| exact.scene.nodes[n as usize].name.clone()),
        found,
    })
}

pub(crate) fn text(r: &Report) -> String {
    let mut out = format!("point {}\n", p3(r.point));
    if let Some(part) = &r.inside {
        out.push_str(&format!(
            "in the material of `{part}`; the nearest surface:\n"
        ));
    }
    for (i, f) in r.found.iter().enumerate() {
        // Two faces of one bore: the step was said already.
        let same = i > 0 && f.pick.path == r.found[i - 1].pick.path;
        if i > 0 {
            out.push_str(if same {
                "also there, of the same step:\n"
            } else {
                "also there:\n"
            });
        }
        hit(&mut out, f, !same);
    }
    out
}

/// One face; `with_step`: also the part, the step and where that step comes from.
fn hit(out: &mut String, f: &Found, with_step: bool) {
    let mut line = |label: &str, text: &str| {
        out.push_str(format!("  {label:<9}{text}").trim_end());
        out.push('\n');
    };
    if with_step {
        step(&mut line, f);
    }
    if let Some(face) = &f.pick.face {
        line("surface", &surface(&face.surface));
        line("face", &facts(face));
        if !face.exact {
            let from_file = f.pick.path.last().is_some_and(|n| read_from_file(&n.kind));
            line(
                "origin",
                if from_file {
                    "a file: datum did not build this body, no source line belongs to one face"
                } else {
                    "approximate: the kernel cannot tell which step inside this one made the face"
                },
            );
        }
    }
}

fn step(line: &mut impl FnMut(&str, &str), f: &Found) {
    line(
        "distance",
        &if f.distance <= ON_IT {
            "0 mm (on the surface)".to_string()
        } else {
            let at = f.pick.point.map(p3).unwrap_or_default();
            format!("{} mm, to {at}", f4(f.distance))
        },
    );
    let path = &f.pick.path;
    let part = path.iter().rposition(|n| n.role == NodeRole::Part);
    if let Some(p) = part {
        let names: Vec<&str> = path[..=p].iter().map(|n| n.name.as_str()).collect();
        line("part", &names.join(" > "));
    }
    let steps = &path[part.map_or(0, |p| p + 1)..];
    if !steps.is_empty() {
        let named: Vec<String> = steps
            .iter()
            .map(|n| {
                let mut s = n.name.clone();
                if n.kind != n.name {
                    s.push_str(&format!(" ({})", n.kind));
                }
                if let Some(c) = n.copy {
                    s.push_str(&format!(" copy {c}"));
                }
                s
            })
            .collect();
        line("feature", &named.join(" > "));
    }
    let made = path.last();
    if let Some(s) = made.and_then(|n| n.source.as_ref()) {
        line("source", &format!("{}  {}", place(s), s.excerpt));
    }
    for step in made
        .map(|n| n.chain.as_slice())
        .unwrap_or_default()
        .iter()
        .rev()
    {
        match step {
            ChainStep::Call { function, .. } if function.starts_with(LEFT_OUT) => {
                line("", function);
            }
            ChainStep::Call { at, .. } => line("called", &format!("{}  {}", place(at), at.excerpt)),
            ChainStep::Loop {
                var,
                pass,
                value,
                at,
            } => {
                let now = match value {
                    Some(v) => format!("{var} = {v}"),
                    None => format!("{var}, pass {} of it", pass + 1),
                };
                line("loop", &format!("{}  {now}", place(at)));
            }
        }
    }
}

fn place(s: &SourceRef) -> String {
    format!("{}:{}:{}", s.file, s.line, s.column)
}

fn facts(f: &Face) -> String {
    let (a, b) = (f.bbox.min, f.bbox.max);
    format!(
        "area {} mm², box x {}..{}  y {}..{}  z {}..{}",
        f4(f.area),
        f4(a[0]),
        f4(b[0]),
        f4(a[1]),
        f4(b[1]),
        f4(a[2]),
        f4(b[2])
    )
}

fn surface(s: &Surface) -> String {
    let side = |internal: &bool| if *internal { "hole" } else { "outside" };
    match s {
        Surface::Plane { normal, .. } => format!("plane, facing {}", p3(*normal)),
        Surface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => format!(
            "cylinder Ø{} ({}), axis {} through {}",
            f4(2.0 * radius),
            side(internal),
            p3(*axis),
            p3(*origin)
        ),
        Surface::Cone {
            origin,
            axis,
            half_angle_deg,
            internal,
            ..
        } => format!(
            "cone, half angle {}° ({}), axis {} through {}",
            f4(half_angle_deg.abs()),
            side(internal),
            p3(*axis),
            p3(*origin)
        ),
        Surface::Sphere {
            center,
            radius,
            internal,
        } => format!(
            "sphere Ø{} ({}) about {}",
            f4(2.0 * radius),
            side(internal),
            p3(*center)
        ),
        Surface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => format!(
            "torus, ring radius {}, tube radius {}, axis {} about {}",
            f4(*major_radius),
            f4(*minor_radius),
            p3(*axis),
            p3(*center)
        ),
        Surface::Other { name } => name.clone(),
    }
}
