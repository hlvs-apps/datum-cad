//! `datum inspect <PATH>`: what a geometry file (`.step` / `.stp` / `.stl`) or a design's
//! built deliverables contain, measured on the exact geometry (the analysis is
//! `datum_core::inspect`). An STL's bodies are its connected mesh components (triangles
//! sharing a corner), ordered by their lowest corner. The report is deterministic text on
//! stdout:
//!
//! - one block per body: volume, area, centroid, tight box, topology, face kinds;
//! - `--section <axis>=<offset>`: the curves the plane cuts from each body (lines and arcs
//!   with their dimensions, other curves as their end points — `--points` lists every
//!   sample);
//! - `--ray x,y,z:dx,dy,dz`: where that line enters and leaves each body;
//! - `--thread [--axis x,y,z:dx,dy,dz]`: the thread of each body (pitch, diameters, flank
//!   angles, hand, the ISO 68-1 profile it matches and how closely) and, last, every screw /
//!   hole pair of the same pitch and hand with its gaps, engagement and axial play (a pair
//!   whose sizes fit but whose hands differ is named as no pair).
//!
//! Exit `0` when the input was read (a body without a thread is a line of the report, not
//! an error), `1` when a design is rejected or a file cannot be read as geometry, `2` for a
//! usage error, `3` on a build without a kernel or when a requested measurement failed
//! (the body table, a `--section`, a `--ray`: an `E0792` on stderr naming the input, the body
//! and the option; the report marks the place `not measured (E0792)`).

use std::path::Path;
use std::process::ExitCode;

/// The parsed `datum inspect` options.
pub(crate) struct InspectArgs<'a> {
    pub path: &'a Path,
    pub sections: &'a [String],
    pub rays: &'a [String],
    pub thread: bool,
    pub axis: Option<&'a str>,
    pub bodies: &'a [usize],
    pub points: bool,
}

/// A line `x,y,z:dx,dy,dz` (mm; an `mm` suffix is allowed on each number).
fn parse_line(spec: &str, what: &str) -> Result<([f64; 3], [f64; 3]), String> {
    let usage = || {
        format!(
            "invalid {what} `{spec}`: expected x,y,z:dx,dy,dz (a point and a direction in mm, \
             e.g. `0,0,-25:1,0,0`)"
        )
    };
    let (p, d) = spec.split_once(':').ok_or_else(usage)?;
    let three = |s: &str| -> Result<[f64; 3], String> {
        let v: Vec<f64> = s
            .split(',')
            .map(|t| {
                let t = t.trim();
                let t = t.strip_suffix("mm").unwrap_or(t).trim();
                if t.is_empty()
                    || !t
                        .chars()
                        .all(|c| c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E'))
                {
                    return Err(usage());
                }
                t.parse::<f64>()
                    .ok()
                    .filter(|x| x.is_finite())
                    .ok_or_else(usage)
            })
            .collect::<Result<_, _>>()?;
        match v.as_slice() {
            [x, y, z] => Ok([*x, *y, *z]),
            _ => Err(usage()),
        }
    };
    let (p, d) = (three(p)?, three(d)?);
    // A point far out of any part (1e300 mm) sends the kernel's line intersection into a
    // search that never ends: refused here, before the kernel sees it.
    if p.iter().any(|x| x.abs() > MAX_COORDINATE_MM) {
        return Err(format!(
            "invalid {what} `{spec}`: the point is more than {MAX_COORDINATE_MM:e} mm (10 km) \
             from the origin — give a point near the part"
        ));
    }
    // (Normalized by its largest component: a huge or tiny direction is still a direction.)
    if datum_core::inspect::unit_dir(d).is_none() {
        return Err(format!("invalid {what} `{spec}`: the direction is zero"));
    }
    Ok((p, d))
}

/// The largest coordinate (mm) a `--ray` / `--axis` point may have: 10 km, far beyond any
/// part, far below where the kernel's line casts stop terminating.
pub(crate) const MAX_COORDINATE_MM: f64 = 1e7;

pub(crate) fn f4(v: f64) -> String {
    // never print `-0.0000`
    let s = format!("{v:.4}");
    if s.trim_start_matches('-')
        .chars()
        .all(|c| c == '0' || c == '.')
    {
        s.trim_start_matches('-').to_string()
    } else {
        s
    }
}

pub(crate) fn p3(p: [f64; 3]) -> String {
    format!("({}, {}, {})", f4(p[0]), f4(p[1]), f4(p[2]))
}

fn p2(p: [f64; 2]) -> String {
    format!("({}, {})", f4(p[0]), f4(p[1]))
}

fn plural(n: usize, one: &str, many: &str) -> String {
    format!("{n} {}", if n == 1 { one } else { many })
}

/// What of a body bounds no volume and why: `1 open shell (4 unshared edges)`.
fn open_parts_text(o: &datum_core::inspect::OpenParts) -> String {
    let mut what = Vec::new();
    if o.shells > 0 {
        what.push(plural(o.shells, "open shell", "open shells"));
    }
    if o.loose_faces > 0 {
        let faces = plural(o.loose_faces, "loose face", "loose faces");
        what.push(match o.through_itself {
            true => format!("a surface of {faces} that runs through itself"),
            false => format!("an open surface of {faces}"),
        });
    }
    let mut why = Vec::new();
    if o.free_edges > 0 {
        why.push(plural(o.free_edges, "unshared edge", "unshared edges"));
    }
    if o.unbalanced_edges > 0 {
        why.push(plural(
            o.unbalanced_edges,
            "misoriented / non-manifold edge",
            "misoriented / non-manifold edges",
        ));
    }
    let mut text = what.join(", ");
    if !why.is_empty() {
        text.push_str(&format!(" ({})", why.join(", ")));
    }
    text
}

/// The body block of the report. A body none of whose shells bounds a volume says so —
/// `volume none — 1 open shell (4 unshared edges)`, its centroid the area's — instead of a
/// bare 0; open shells next to closed ones are named on their own line, left out of the
/// volume. Numbers the kernel does not know closely are followed by how far they may be off.
pub(crate) fn survey_lines(s: &datum_core::inspect::Survey) -> Vec<String> {
    // The kernel's own threshold for "no volume" (the centroid then comes from the area).
    let no_volume = s.volume.abs() <= 1e-12;
    // Half of the last digit printed: a number known to that is printed as it is.
    let digits: f64 = 5e-5;
    let mut out = if no_volume && !s.open.is_empty() {
        vec![format!(
            "  volume none — {}   area {} mm²   area centroid {}",
            open_parts_text(&s.open),
            f4(s.area),
            p3(s.centroid)
        )]
    } else {
        vec![format!(
            "  volume {} mm³   area {} mm²   {}centroid {}",
            f4(s.volume),
            f4(s.area),
            if no_volume { "area " } else { "" },
            p3(s.centroid)
        )]
    };
    if !no_volume && !s.open.is_empty() {
        out.push(format!(
            "  left out of the volume (bounds none, area counted): {}",
            open_parts_text(&s.open)
        ));
    }
    let off: Vec<String> = [
        ("volume", s.volume_error, digits.max(1e-6 * s.volume), "mm³"),
        ("area", s.area_error, digits.max(1e-6 * s.area), "mm²"),
        ("centroid", s.centroid_error, 1e-4, "mm"),
    ]
    .iter()
    .filter(|(_, error, close, _)| s.area > 0.0 && (error.is_nan() || error > close))
    .map(|(what, error, _, unit)| {
        if error.is_finite() {
            format!("{what} off by up to {error:.1e} {unit}")
        } else {
            format!("{what} off by an unknown amount")
        }
    })
    .collect();
    if !off.is_empty() {
        out.push(format!("  not measured closely: {}", off.join(", ")));
    }
    let (a, b) = (s.bbox_min, s.bbox_max);
    out.push(format!(
        "  box x {}..{}  y {}..{}  z {}..{}  ({} × {} × {})",
        f4(a[0]),
        f4(b[0]),
        f4(a[1]),
        f4(b[1]),
        f4(a[2]),
        f4(b[2]),
        f4(b[0] - a[0]),
        f4(b[1] - a[1]),
        f4(b[2] - a[2])
    ));
    let kinds: Vec<String> = datum_core::inspect::SURFACE_KINDS
        .iter()
        .zip(s.face_kinds)
        .filter(|(_, n)| *n > 0)
        .map(|(k, n)| format!("{n} {k}"))
        .collect();
    out.push(format!(
        "  {}, {}, {} ({}), {}",
        plural(s.solids, "solid", "solids"),
        plural(s.shells, "shell", "shells"),
        plural(s.faces, "face", "faces"),
        kinds.join(", "),
        plural(s.edges, "edge", "edges")
    ));
    out
}

/// One section curve as a report line (in the section plane's coordinates).
pub(crate) fn curve_line(
    axis: usize,
    c: &datum_core::inspect::SectionCurve,
    points: bool,
) -> String {
    use datum_core::inspect::{classify_curve, Planar};
    match classify_curve(axis, c) {
        Planar::Line { from, to, exact } => {
            let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
            let mut ang = dy.atan2(dx).to_degrees();
            // an undirected line: (-90°, 90°]
            if ang <= -90.0 {
                ang += 180.0;
            } else if ang > 90.0 {
                ang -= 180.0;
            }
            format!(
                "    line{}  {} → {}  length {}  angle {:.3}°",
                if exact { " " } else { "≈" },
                p2(from),
                p2(to),
                f4((dx * dx + dy * dy).sqrt()),
                ang
            )
        }
        Planar::Arc {
            centre,
            radius,
            from,
            to,
            exact,
        } => format!(
            "    arc{}   centre {}  r {}  {} → {}",
            if exact { " " } else { "≈" },
            p2(centre),
            f4(radius),
            p2(from),
            p2(to)
        ),
        Planar::Curve { points: pts } => {
            let mut s = format!(
                "    curve  {} points  {} → {}",
                pts.len(),
                pts.first().map(|&p| p2(p)).unwrap_or_default(),
                pts.last().map(|&p| p2(p)).unwrap_or_default()
            );
            if points {
                for p in &pts {
                    s.push_str(&format!("\n      {} {}", f4(p[0]), f4(p[1])));
                }
            }
            s
        }
    }
}

/// A measured hand as the report names it.
fn hand_name(h: Option<datum_core::inspect::Hand>) -> &'static str {
    h.map_or("hand undetermined", datum_core::inspect::Hand::name)
}

/// The thread block of the report.
pub(crate) fn thread_lines(f: &datum_core::inspect::ThreadFit, rays: usize) -> Vec<String> {
    let u = f.axis.dir;
    let pitches = ((f.window.1 - f.window.0) / f.pitch).round() as usize;
    let want = ((30f64).to_radians().tan() / f.iso.scale)
        .atan()
        .to_degrees();
    let flanks = match f.flanks {
        Ok((a, b)) => format!("flanks {a:.2}° / {b:.2}° (ISO {want:.2}° at this scale)"),
        Err(_) => "flanks not measured (E0792)".to_string(),
    };
    vec![
        format!(
            "  thread: {}, {}, axis {} through {}",
            if f.internal {
                "internal (read on the innermost surface)"
            } else {
                "external (read on the outermost surface)"
            },
            hand_name(f.hand),
            p3(u),
            p3(f.axis.point)
        ),
        format!(
            "    pitch {}   major Ø{}   minor Ø{}   {flanks}   roundness {}",
            f4(f.pitch),
            f4(f.major),
            f4(f.minor),
            f4(f.roundness)
        ),
        format!(
            "    ISO 68-1 external profile {} scaled radially ×{}: deviation rms {}, max {} mm{}",
            if f.iso.standard {
                format!(
                    "M{} × {} (an ISO 261 size; major ÷ nominal)",
                    datum_core::ir::format_value(f.iso.nominal),
                    f4(f.pitch)
                )
            } else {
                format!("M{} × {}", f4(f.iso.nominal), f4(f.pitch))
            },
            f4(f.iso.scale),
            f4(f.iso.rms),
            f4(f.iso.max),
            if f.iso.rms <= 0.01 * f.pitch {
                ""
            } else {
                "  — NOT this profile"
            }
        ),
        format!(
            "    pitch Ø{}; free fit from crest + pitch Ø: M{} ×{}",
            f4(f.iso.pitch_diameter),
            f4(f.iso.fit_nominal),
            f4(f.iso.fit_scale)
        ),
        format!(
            "    measured over {} {} ({}..{} mm along the axis), {} rays",
            pitches,
            if pitches == 1 { "pitch" } else { "pitches" },
            f4(f.window.0),
            f4(f.window.1),
            rays
        ),
    ]
}

/// The `--thread` block of one body from what [`datum_core::inspect::fit_thread`] returned:
/// the report lines, and the reason of the `E0792` when the requested measurement failed —
/// wholly (a kernel ray query: `thread: not measured (E0792)`) or in part (a flank the
/// profile does not resolve: its place in the report marked). A body without a thread is a
/// `thread: none — …` line and no failure.
pub(crate) fn thread_block(
    fit: &Result<(datum_core::inspect::ThreadFit, usize), datum_core::inspect::ThreadMiss>,
) -> (Vec<String>, Option<String>) {
    use datum_core::inspect::ThreadMiss;
    match fit {
        Ok((f, rays)) => (
            thread_lines(f, *rays),
            f.flanks
                .as_ref()
                .err()
                .map(|why| format!("the flank angles: {why}")),
        ),
        Err(ThreadMiss::NoThread(why)) => (vec![format!("  thread: none — {why}")], None),
        Err(ThreadMiss::Failed(why)) => (
            vec!["  thread: not measured (E0792)".to_string()],
            Some(why.clone()),
        ),
    }
}

/// `datum inspect`.
pub(crate) fn run_inspect(a: &InspectArgs) -> ExitCode {
    if let Some(code) = crate::missing_file_guard(a.path) {
        return code;
    }
    let mut sections = Vec::with_capacity(a.sections.len());
    for s in a.sections {
        match datum_core::draw::parse_section_spec(s) {
            Ok(spec) => sections.push(spec),
            Err(msg) => {
                eprintln!("error: {msg}");
                return ExitCode::from(2);
            }
        }
    }
    let mut rays = Vec::with_capacity(a.rays.len());
    for r in a.rays {
        match parse_line(r, "--ray") {
            Ok(l) => rays.push(l),
            Err(msg) => {
                eprintln!("error: {msg}");
                return ExitCode::from(2);
            }
        }
    }
    let axis = match a.axis.map(|s| parse_line(s, "--axis")).transpose() {
        // `parse_line` refused a zero direction, so the unit one exists.
        Ok(ax) => ax.map(|(point, dir)| datum_core::inspect::Axis {
            point,
            dir: datum_core::inspect::unit_dir(dir).unwrap_or(dir),
        }),
        Err(msg) => {
            eprintln!("error: {msg}");
            return ExitCode::from(2);
        }
    };
    if axis.is_some() && !a.thread {
        eprintln!("error: --axis is the thread axis: use it with --thread");
        return ExitCode::from(2);
    }
    if a.bodies.contains(&0) {
        eprintln!("error: --body counts from 1");
        return ExitCode::from(2);
    }
    inspect(a, &sections, &rays, axis)
}

/// The bodies of an STL file ([`datum_core::inspect::mesh_bodies`]: its connected mesh
/// components, corners within the kernel's sewing tolerance one vertex, zero-area facets
/// dropped, a cavity shell part of the body around it; ordered by their lowest corner),
/// each read by the kernel on its own — so every body gets its own volume, centroid and
/// box, and `--body N` selects one. A one-body mesh is read exactly as the file is. The
/// kernel reads the file first (an unreadable one is the kernel's error); a mesh the split
/// cannot parse or decide is measured as one body, with a note saying so.
#[cfg(feature = "occt")]
fn stl_bodies(
    backend: &mut datum_occt::OcctBackend,
    path: &Path,
    shown: &str,
) -> Result<Vec<datum_core::geom::Handle>, String> {
    use datum_core::geom::GeometryBackend;
    use datum_core::inspect::{ascii_stl, mesh_bodies, parse_stl};
    let (whole, _) = backend.import_stl(path).map_err(|e| e.message)?;
    let split = std::fs::read(path)
        .map_err(|e| e.to_string())
        .and_then(|bytes| parse_stl(&bytes));
    let split = split.and_then(|tris| mesh_bodies(&tris).map(|bodies| (tris, bodies)));
    let (tris, bodies) = match split {
        Ok(split) => split,
        Err(why) => {
            eprintln!(
                "note: `{shown}`: the mesh could not be split into its bodies ({why}); it is \
                 measured as one body"
            );
            return backend.solids_of(whole).map_err(|e| e.message);
        }
    };
    if bodies.len() <= 1 {
        return backend.solids_of(whole).map_err(|e| e.message);
    }
    // The kernel reads STL from a file: each body is staged as its own (exact) STL.
    let stage = tempfile::Builder::new()
        .prefix("datum-inspect-")
        .tempdir()
        .map_err(|e| format!("cannot stage its {} bodies: {e}", bodies.len()))?;
    let mut out = Vec::with_capacity(bodies.len());
    for (i, body) in bodies.iter().enumerate() {
        let file = stage.path().join(format!("body-{}.stl", i + 1));
        std::fs::write(&file, ascii_stl(&tris, body))
            .map_err(|e| format!("cannot stage body {}: {e}", i + 1))?;
        let (h, _) = backend
            .import_stl(&file)
            .map_err(|e| format!("body {}: {}", i + 1, e.message))?;
        out.push(h);
    }
    Ok(out)
}

/// Whether each stretch between consecutive hits `ts` of the line `o + t · du` (`du` a unit
/// vector) is in material: its midpoint classified against the body's solid by the kernel
/// (exact), or — a mesh, which the kernel does not hold as a solid — by ray parity
/// ([`datum_core::inspect::inside_by_parity`]). `Ok(None)`: a body that bounds no volume has
/// no material to tell; `Err`: the state is undecided (a failed measurement).
#[cfg(feature = "occt")]
fn stretch_states(
    backend: &mut datum_occt::OcctBackend,
    h: datum_core::geom::Handle,
    survey: &datum_core::inspect::Survey,
    o: [f64; 3],
    du: [f64; 3],
    ts: &[f64],
) -> Result<Option<Vec<bool>>, String> {
    use datum_core::geom::{GeometryBackend, PointClass};
    use datum_core::inspect::{inside_by_parity, stretch_midpoints};
    if !survey.open.is_empty() {
        return Ok(None);
    }
    let mids = stretch_midpoints(o, du, ts);
    if mids.is_empty() {
        return Ok(Some(Vec::new()));
    }
    match backend.classify_points(h, &mids, 1e-6) {
        Ok(classes) if classes.len() == mids.len() => Ok(Some(
            classes
                .into_iter()
                .map(|c| matches!(c, PointClass::Inside))
                .collect(),
        )),
        _ => {
            let mut cast = |r: &[[f64; 6]]| backend.ray_hits(h, r).map_err(|e| e.message);
            inside_by_parity(&mut cast, &mids)
                .map(Some)
                .map_err(|why| format!("which stretches are in material is undecided: {why}"))
        }
    }
}

/// The `E0792` of a requested measurement that failed: on stderr, naming the input, the body
/// and the option (`--ray 0,0,0:1,0,0`, `--section z=3`, or the body table itself), while the
/// report on stdout marks the place `not measured (E0792)`. `datum inspect` then exits `3`.
#[cfg(feature = "occt")]
fn measurement_failed(shown: &str, body: usize, name: &str, option: &str, why: &str) {
    eprintln!("[E0792] Error: `{shown}` body {body} `{name}`: {option}: {why}");
}

#[cfg(feature = "occt")]
fn inspect(
    a: &InspectArgs,
    sections: &[datum_core::draw::SectionSpec],
    rays: &[([f64; 3], [f64; 3])],
    axis: Option<datum_core::inspect::Axis>,
) -> ExitCode {
    use datum_core::geom::{GeometryBackend, Handle};
    use datum_core::inspect::{
        fit_pair, fit_thread, is_pair, line_material, ray_report, sizes_pair, ThreadFit,
    };
    use datum_occt::OcctBackend;

    let mut backend = OcctBackend::new();
    let shown = a.path.display().to_string();
    let ext = a
        .path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let stem = a
        .path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("body")
        .to_string();
    let (kind, bodies): (&str, Vec<(Handle, String)>) = match ext.as_str() {
        "step" | "stp" => match backend.import_step_bodies(a.path) {
            Ok(b) => ("STEP", b),
            Err(e) => {
                eprintln!("error: cannot read `{shown}` as STEP: {}", e.message);
                return ExitCode::FAILURE;
            }
        },
        "stl" => match stl_bodies(&mut backend, a.path, &shown) {
            Ok(hs) => (
                "STL",
                hs.into_iter()
                    .enumerate()
                    .map(|(i, h)| {
                        (
                            h,
                            if i == 0 {
                                stem.clone()
                            } else {
                                format!("{stem} #{}", i + 1)
                            },
                        )
                    })
                    .collect(),
            ),
            Err(msg) => {
                eprintln!("error: cannot read `{shown}` as STL: {msg}");
                return ExitCode::FAILURE;
            }
        },
        _ => {
            let result = crate::compile_input(a.path);
            let source = result.source_map(&shown);
            if !result.accepted() {
                eprint!(
                    "{}",
                    datum_core::diag::render_all_mapped(&result.diagnostics, &source)
                );
                eprintln!("error: `{shown}` rejected");
                return ExitCode::FAILURE;
            }
            // An accepted design's notes and warnings still reach the user (as `draw` does).
            if !result.diagnostics.is_empty() {
                eprint!(
                    "{}",
                    datum_core::diag::render_all_mapped(&result.diagnostics, &source)
                );
            }
            let Some(design) = result.design.as_ref() else {
                eprintln!("error: internal: compile succeeded but produced no IR");
                return ExitCode::from(2);
            };
            let mut bodies = Vec::new();
            for emit in &result.emits {
                let Some(root) = emit.shape else {
                    println!(
                        "note: `{}` is a purchased part: nothing to inspect",
                        emit.name
                    );
                    continue;
                };
                let lowered = match datum_core::geom::lower_shape_to_with_warnings(
                    design,
                    &mut backend,
                    root,
                ) {
                    Ok(l) => l,
                    Err(diags) => {
                        eprint!("{}", datum_core::diag::render_all_mapped(&diags, &source));
                        eprintln!("error: `{}` could not be built", emit.name);
                        return ExitCode::FAILURE;
                    }
                };
                // Build warnings (W0491, a `cut_opt` that removed nothing) are the caller's to print.
                crate::render_warnings(&lowered.warnings, &source);
                match backend.solids_of(lowered.handle) {
                    Ok(hs) => {
                        let n = hs.len();
                        for (i, h) in hs.into_iter().enumerate() {
                            let name = if n == 1 {
                                emit.name.clone()
                            } else {
                                format!("{} #{}", emit.name, i + 1)
                            };
                            bodies.push((h, name));
                        }
                    }
                    Err(e) => {
                        eprintln!("error: `{}`: {}", emit.name, e.message);
                        return ExitCode::FAILURE;
                    }
                }
            }
            ("design", bodies)
        }
    };
    for &b in a.bodies {
        if b > bodies.len() {
            eprintln!(
                "error: --body {b}: `{shown}` has {}",
                plural(bodies.len(), "body", "bodies")
            );
            return ExitCode::from(2);
        }
    }
    println!(
        "{shown}: {} ({kind})",
        plural(bodies.len(), "body", "bodies")
    );
    let mut fits: Vec<(usize, ThreadFit)> = Vec::new();
    // Requested measurements that failed (each an `E0792` on stderr): the exit is then `3`.
    let mut failed = 0usize;
    for (i, (h, name)) in bodies.iter().enumerate() {
        let n = i + 1;
        if !a.bodies.is_empty() && !a.bodies.contains(&n) {
            continue;
        }
        println!();
        let shown_name = if name.is_empty() { "(unnamed)" } else { name };
        println!("body {n}: {shown_name}");
        let survey = match backend.survey(*h) {
            Ok(s) => s,
            Err(e) => {
                println!("  not measured (E0792)");
                measurement_failed(&shown, n, shown_name, "the body table", &e.message);
                failed += 1;
                continue;
            }
        };
        for l in survey_lines(&survey) {
            println!("{l}");
        }
        for (spec, raw) in sections.iter().zip(a.sections) {
            let ax = spec.axis.index();
            let label = format!(
                "{}={}",
                spec.axis.letter().to_ascii_lowercase(),
                datum_core::ir::format_value(spec.offset)
            );
            let (u, v) = datum_core::inspect::plane_axes(ax);
            match backend.section_curves(*h, ax, spec.offset) {
                Ok(curves) if curves.is_empty() => {
                    println!("  section {label}: misses the body");
                }
                Ok(curves) => {
                    println!(
                        "  section {label} ({u}, {v}): {}",
                        plural(curves.len(), "curve", "curves")
                    );
                    for c in &curves {
                        println!("{}", curve_line(ax, c, a.points));
                    }
                }
                Err(e) => {
                    println!("  section {label}: not measured (E0792)");
                    let option = format!("--section {raw}");
                    measurement_failed(&shown, n, shown_name, &option, &e.message);
                    failed += 1;
                }
            }
        }
        for (&(o, d), raw) in rays.iter().zip(a.rays) {
            let option = format!("--ray {raw}");
            let mut fail = |why: &str| {
                measurement_failed(&shown, n, shown_name, &option, why);
                failed += 1;
            };
            // (`parse_line` refused a zero direction; a huge or tiny one normalizes.)
            let Some(du) = datum_core::inspect::unit_dir(d) else {
                println!("  ray {}: not measured (E0792)", p3(o));
                fail("the direction is not a direction");
                continue;
            };
            let mut cast = |r: &[[f64; 6]]| backend.ray_hits(*h, r).map_err(|e| e.message);
            let ts = match ray_report(&mut cast, o, d) {
                Ok(ts) => ts,
                Err(e) => {
                    println!("  ray {} → {}: not measured (E0792)", p3(o), p3(du));
                    fail(&e);
                    continue;
                }
            };
            if ts.is_empty() {
                println!("  ray {} → {}: misses the body", p3(o), p3(du));
                continue;
            }
            let at = |t: f64| p3([o[0] + t * du[0], o[1] + t * du[1], o[2] + t * du[2]]);
            let hits_only = |why: &str| {
                println!(
                    "  ray {} → {}: {}",
                    p3(o),
                    p3(du),
                    plural(ts.len(), "boundary hit", "boundary hits")
                );
                for t in &ts {
                    println!("    t {}  at {}", f4(*t), at(*t));
                }
                println!("    in material: {why}");
            };
            let line = match stretch_states(&mut backend, *h, &survey, o, du, &ts) {
                Ok(Some(inside)) => line_material(&ts, &inside),
                Ok(None) => {
                    hits_only(&format!(
                        "not defined — the body has {}",
                        open_parts_text(&survey.open)
                    ));
                    continue;
                }
                Err(why) => Err(why),
            };
            let line = match line {
                Ok(line) => line,
                Err(why) => {
                    hits_only("not measured (E0792)");
                    fail(&why);
                    continue;
                }
            };
            let touches = line.touch.iter().filter(|&&t| t).count();
            let mut head = plural(ts.len() - touches, "crossing", "crossings");
            if touches > 0 {
                head.push_str(&format!(", {}", plural(touches, "touch", "touches")));
            }
            println!("  ray {} → {}: {head}", p3(o), p3(du));
            for (t, touch) in ts.iter().zip(&line.touch) {
                let mark = if *touch { "  touch" } else { "" };
                println!("    t {}  at {}{mark}", f4(*t), at(*t));
            }
            if line.spans.is_empty() {
                println!("    in material: none — the line only touches the body");
            } else {
                let spans: Vec<String> = line
                    .spans
                    .iter()
                    .map(|(a, b)| format!("{}..{} ({})", f4(*a), f4(*b), f4(b - a)))
                    .collect();
                println!("    in material: {}", spans.join(", "));
            }
        }
        if a.thread {
            let mut cast = |r: &[[f64; 6]]| backend.ray_hits(*h, r).map_err(|e| e.message);
            let result = fit_thread(&mut cast, &survey, axis);
            let (lines, failure) = thread_block(&result);
            for l in lines {
                println!("{l}");
            }
            if let Some(why) = failure {
                measurement_failed(&shown, n, shown_name, "--thread", &why);
                failed += 1;
            }
            if let Ok((fit, _)) = result {
                fits.push((n, fit));
            }
        }
    }
    if a.thread {
        println!();
        let mut lines = Vec::new();
        for (i, s) in &fits {
            for (j, hfit) in &fits {
                if i == j || !sizes_pair(s, hfit) {
                    continue;
                }
                // the sizes fit, the hands do not (or one could not be read): no pair
                if !is_pair(s, hfit) {
                    lines.push(format!(
                        "  body {i} in body {j}: not a pair — the sizes fit, but the screw is \
                         {} and the hole {}",
                        hand_name(s.hand),
                        hand_name(hfit.hand)
                    ));
                    continue;
                }
                lines.push(match fit_pair(s, hfit) {
                    Ok(p) => format!(
                        "  body {i} in body {j}: flank gap {}  axial play {}  engagement {}  \
                         crest gap {}  root gap {}",
                        f4(p.flank_gap),
                        f4(p.axial_play),
                        f4(p.engagement),
                        f4(p.crest_gap),
                        f4(p.root_gap)
                    ),
                    Err(why) => format!("  body {i} in body {j}: {why}"),
                });
            }
        }
        if lines.is_empty() {
            println!(
                "screw / hole pairs: none (no two threads of one pitch where one fits the other)"
            );
        } else {
            println!(
                "screw / hole pairs (mm; same pitch and hand, compared coaxially, the screw \
                 centred axially; engagement / crest gap / root gap are radial):"
            );
            for l in lines {
                println!("{l}");
            }
        }
    }
    if failed > 0 {
        eprintln!(
            "error: {} on `{shown}` failed (E0792 above)",
            plural(failed, "requested measurement", "requested measurements")
        );
        return ExitCode::from(crate::EXIT_INDETERMINATE);
    }
    ExitCode::SUCCESS
}

#[cfg(not(feature = "occt"))]
fn inspect(
    _a: &InspectArgs,
    _sections: &[datum_core::draw::SectionSpec],
    _rays: &[([f64; 3], [f64; 3])],
    _axis: Option<datum_core::inspect::Axis>,
) -> ExitCode {
    eprintln!(
        "error: this `datum` was built without a geometry kernel (--no-default-features); `inspect` \
         measures geometry and needs the `occt` feature"
    );
    ExitCode::from(crate::EXIT_INDETERMINATE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_parse_with_and_without_units() {
        assert_eq!(
            parse_line("0,0,-25:1,0,0", "--ray"),
            Ok(([0.0, 0.0, -25.0], [1.0, 0.0, 0.0]))
        );
        assert_eq!(
            parse_line(" 1mm, 2 ,3.5mm : 0,0,2 ", "--ray"),
            Ok(([1.0, 2.0, 3.5], [0.0, 0.0, 2.0]))
        );
        for bad in [
            "",
            "1,2,3",
            "1,2:0,0,1",
            "1,2,3:0,0,0",
            "a,b,c:1,0,0",
            "1,2,3:inf,0,0",
        ] {
            assert!(parse_line(bad, "--ray").is_err(), "`{bad}`");
        }
    }

    // Value: protects=a ray / axis point beyond ±1e7 mm is a usage error before the kernel
    // casts (`--ray=1e300,5,5:1,0,0` spun in the kernel's line intersection for ever), while
    // 10 km itself and a huge DIRECTION still parse; fails_when=parse_line accepts any finite
    // point; why_new=only non-finite numbers were refused; seam=none; no_claim=`--section`
    // offsets (parsed by datum-core)
    #[test]
    fn a_point_beyond_ten_km_is_refused() {
        for bad in ["1e300,5,5:1,0,0", "0,-1.1e7,0:0,0,1", "0,0,2e7mm:1,0,0"] {
            let err = parse_line(bad, "--ray").expect_err(bad);
            assert!(err.contains("10 km"), "{bad}: {err}");
        }
        assert!(parse_line("1e7,-1e7,0:1e300,0,0", "--ray").is_ok());
        assert!(parse_line("1e300,0,0:0,0,1", "--axis").is_err());
    }

    // Value: protects=a `--thread` measurement that FAILED — a kernel ray query, or a flank
    // the profile does not resolve — is reported as `not measured (E0792)` with the reason for
    // stderr (the caller's E0792, exit 3), while a body without a thread stays a plain
    // `thread: none — …` line and a measured thread prints exactly as before;
    // fails_when=the kernel error is printed as `thread: none — …` (exit 0) or an unresolved
    // flank as `NaN° / NaN°`; why_new=no test drove the thread block's failure paths (OCCT has
    // no deterministic ray failure); seam=fit_thread's ThreadMiss (datum-core tests);
    // no_claim=the exit code itself (the shared `failed` counter, cli_inspect_failures.rs).
    #[test]
    fn a_failed_thread_measurement_is_marked_and_named_for_e0792() {
        use datum_core::inspect::{Axis, IsoMatch, ThreadFit, ThreadMiss};
        let (lines, failure) = thread_block(&Err(ThreadMiss::Failed("ray_hits: boom".into())));
        assert_eq!(lines, ["  thread: not measured (E0792)"]);
        assert_eq!(failure.as_deref(), Some("ray_hits: boom"));
        let (lines, failure) = thread_block(&Err(ThreadMiss::NoThread("a plain rod".into())));
        assert_eq!(lines, ["  thread: none — a plain rod"]);
        assert_eq!(failure, None);
        let fit = |flanks: Result<(f64, f64), String>| ThreadFit {
            axis: Axis {
                point: [0.0; 3],
                dir: [0.0, 0.0, 1.0],
            },
            internal: false,
            window: (-2.0, 2.0),
            pitch: 1.0,
            major: 6.0,
            minor: 4.8,
            flanks,
            roundness: 0.0,
            iso: IsoMatch {
                nominal: 6.0,
                standard: true,
                scale: 1.0,
                fit_nominal: 6.0,
                fit_scale: 1.0,
                pitch_diameter: 5.35,
                rms: 0.001,
                max: 0.002,
            },
            profile: Vec::new(),
            hand: None,
        };
        let (lines, failure) = thread_block(&Ok((fit(Ok((30.0, 30.0))), 3000)));
        assert_eq!(failure, None);
        assert_eq!(
            lines[1],
            "    pitch 1.0000   major Ø6.0000   minor Ø4.8000   flanks 30.00° / 30.00° (ISO \
             30.00° at this scale)   roundness 0.0000"
        );
        let why = "the rising flank has 0 samples between 20 % and 80 % of the depth";
        let (lines, failure) = thread_block(&Ok((fit(Err(why.into())), 3000)));
        assert_eq!(
            lines[1],
            "    pitch 1.0000   major Ø6.0000   minor Ø4.8000   flanks not measured (E0792)   \
             roundness 0.0000"
        );
        assert!(lines.iter().all(|l| !l.contains("NaN")), "{lines:?}");
        assert_eq!(failure, Some(format!("the flank angles: {why}")));
    }

    #[test]
    fn numbers_never_print_negative_zero() {
        assert_eq!(f4(-0.00001), "0.0000");
        assert_eq!(f4(-1.5), "-1.5000");
    }

    // Value: protects=the body line names what bounds no volume — `volume none — …` when
    // nothing does, a `left out of the volume` line when open shells sit next to closed ones —
    // and a closed body's line is unchanged; fails_when=an open body prints a bare
    // `volume 0.0000`, a partly open one hides the shells it left out, or a closed one gains a
    // note; why_new=the CLI test covers only the all-open and all-closed kernel cases;
    // seam=none; no_claim=the kernel's counts (survey_volume.rs).
    #[test]
    fn the_body_line_names_what_bounds_no_volume() {
        use datum_core::inspect::{OpenParts, Survey};
        let body = |volume: f64, open: OpenParts| Survey {
            volume,
            area: 6.0,
            centroid: [0.5, 0.5, 0.5],
            moments: [1.0, 1.0, 1.0],
            axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            bbox_min: [0.0; 3],
            bbox_max: [1.0; 3],
            solids: 1,
            shells: 2,
            faces: 6,
            edges: 12,
            face_kinds: [6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            open,
            volume_error: 0.0,
            area_error: 1e-12,
            centroid_error: 1e-12,
            inertia_error: 0.0,
        };
        let closed = survey_lines(&body(1.0, OpenParts::default()));
        assert_eq!(
            closed[0],
            "  volume 1.0000 mm³   area 6.0000 mm²   centroid (0.5000, 0.5000, 0.5000)"
        );
        assert_eq!(closed.len(), 3, "{closed:?}");
        let one_open = OpenParts {
            shells: 1,
            loose_faces: 0,
            free_edges: 1,
            unbalanced_edges: 2,
            through_itself: false,
        };
        let open = survey_lines(&body(0.0, one_open));
        assert_eq!(
            open[0],
            "  volume none — 1 open shell (1 unshared edge, 2 misoriented / non-manifold \
             edges)   area 6.0000 mm²   area centroid (0.5000, 0.5000, 0.5000)"
        );
        assert_eq!(open.len(), 3, "{open:?}");
        let through_itself = OpenParts {
            loose_faces: 14,
            through_itself: true,
            ..OpenParts::default()
        };
        let through_itself = survey_lines(&body(0.0, through_itself));
        assert_eq!(
            through_itself[0],
            "  volume none — a surface of 14 loose faces that runs through itself   area 6.0000 mm²   \
             area centroid (0.5000, 0.5000, 0.5000)"
        );
        let partly = survey_lines(&body(1.0, one_open));
        assert_eq!(partly[0], closed[0]);
        assert_eq!(
            partly[1],
            "  left out of the volume (bounds none, area counted): 1 open shell (1 unshared \
             edge, 2 misoriented / non-manifold edges)"
        );
        assert_eq!(partly.len(), 4, "{partly:?}");
        let mut flat = body(0.0, OpenParts::default());
        flat.volume_error = 3e-13;
        let flat = survey_lines(&flat);
        assert_eq!(
            flat[0],
            "  volume 0.0000 mm³   area 6.0000 mm²   area centroid (0.5000, 0.5000, 0.5000)"
        );
        assert_eq!(flat.len(), 3, "{flat:?}");
    }

    // Value: protects=a volume, area or centroid the kernel does not know closely is not printed as
    // if it did: a line says how far it may be off; fails_when=the error of the measure stops at the
    // survey, or a body measured closely gains the line; why_new=the survey had no error;
    // seam=none; no_claim=which bodies the kernel cannot measure closely (none of the examples).
    #[test]
    fn the_body_line_says_what_is_not_known_closely() {
        use datum_core::inspect::{OpenParts, Survey};
        let lines = |[volume_error, area_error, centroid_error]: [f64; 3]| {
            survey_lines(&Survey {
                volume: 1.0,
                area: 6.0,
                centroid: [0.5; 3],
                moments: [1.0; 3],
                axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                bbox_min: [0.0; 3],
                bbox_max: [1.0; 3],
                solids: 1,
                shells: 1,
                faces: 6,
                edges: 12,
                face_kinds: [6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                open: OpenParts::default(),
                volume_error,
                area_error,
                centroid_error,
                inertia_error: 0.0,
            })
        };
        assert_eq!(lines([1e-7, 1e-7, 1e-5]).len(), 3);
        // Less than the digits printed show, though a flat body's volume is all error.
        assert_eq!(lines([4e-5, 4e-5, 1e-5]).len(), 3);
        for (errors, want) in [
            (
                [0.02, 1e-7, 0.003],
                "volume off by up to 2.0e-2 mm³, centroid off by up to 3.0e-3 mm",
            ),
            ([1e-7, f64::INFINITY, 1e-5], "area off by an unknown amount"),
        ] {
            let measured = lines(errors);
            assert_eq!(measured.len(), 4, "{measured:?}");
            assert_eq!(measured[1], format!("  not measured closely: {want}"));
        }
    }
}
