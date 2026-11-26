//! `datum simulate --motion` (and `--motion` on `build` / `verify`) — the on-demand motion
//! check of every `ride(...)` (wave W6b, task T12; plan OV5 / OV6).
//!
//! Per ride, in ride order (stdout, deterministic):
//!
//! 1. **The headline** — links, pitch, the link KINDS and the span checked: the complete
//!    circulation, or the link pattern's period when that is a proven period (OV6).
//! 2. **Joint ranges** — one row per kind pair and DOF (a ball's `tilt` / `twist`, a
//!    hinge's `turn` / `off-axis`): the range, the worst SAMPLED value (joint, phase), the
//!    CERTIFIED bound over the whole span, and PASS / FAIL / INDETERMINATE.
//! 3. **The tensioner** — the closing travel sampled and certified over the span, and the
//!    travel left at either end.
//! 4. **Chord deviation** — per kind, the worst chord-vs-path distance (certified).
//! 5. **Clearance** — moving bodies vs the structure and each other: pairs proven clear
//!    (the smallest certified clearance), colliding and undecided, with the samples and
//!    kernel calls it took.
//!
//! Then the diagnostics (stderr, with carets): `E0757` a joint out of its range at some
//! phase, `E0758` a loop that cannot close / an irregular motion, `E0759` a collision at
//! some phase, `W0750` an undecided bound. LAST, under its own header, the wall-clock
//! timings (the only non-deterministic lines).
//!
//! The verdict: FAIL (exit 1) on any of the errors, INDETERMINATE (exit 3) on an undecided
//! bound, else PASS.

use datum_core::assembly::AssemblyGraph;
use datum_core::diag::{render_all_mapped, SourceMap};
use datum_core::discharge::Status;
use datum_core::ir::Design;
use datum_core::ride_motion::{ClearanceReport, RideMotion};
use datum_core::route::{DofReport, MotionReport, MotionSpan, Verdict};
use datum_core::Diagnostic;

fn deg(rad: f64) -> String {
    if !rad.is_finite() {
        return if rad > 0.0 {
            "+inf".into()
        } else {
            "-inf".into()
        };
    }
    format!("{:.3}°", rad.to_degrees())
}

fn mm(v: f64) -> String {
    if !v.is_finite() {
        return if v > 0.0 {
            "+inf".into()
        } else {
            "-inf".into()
        };
    }
    let r = (v * 1000.0).round() / 1000.0;
    format!("{:.3}", if r == 0.0 { 0.0 } else { r })
}

fn verdict_tag(v: Verdict) -> &'static str {
    match v {
        Verdict::Pass => "PASS",
        Verdict::Indeterminate => "INDETERMINATE",
        Verdict::Fail => "FAIL",
    }
}

/// A row cell for a measure's range.
fn range_cell(limits: (f64, f64)) -> String {
    if limits.0 == f64::NEG_INFINITY {
        format!("≤ {}", deg(limits.1))
    } else {
        format!("{}..{}", deg(limits.0), deg(limits.1))
    }
}

/// The worst sampled value of a measure toward its binding limit.
fn worst_cell(d: &DofReport) -> (f64, usize, f64) {
    let (lo, hi) = d.limits;
    // The side nearer to (or beyond) its limit.
    let up = hi - d.max.value;
    let down = if lo == f64::NEG_INFINITY {
        f64::INFINITY
    } else {
        d.min.value - lo
    };
    if up <= down {
        (d.max.value, d.max.index, d.max.phase)
    } else {
        (d.min.value, d.min.index, d.min.phase)
    }
}

fn bound_cell(d: &DofReport) -> String {
    if d.limits.0 == f64::NEG_INFINITY {
        format!("≤ {}", deg(d.bound_max))
    } else {
        format!("{}..{}", deg(d.bound_min), deg(d.bound_max))
    }
}

fn table(rows: &[Vec<String>]) -> String {
    let n = rows.iter().map(Vec::len).max().unwrap_or(0);
    let mut w = vec![0usize; n];
    for r in rows {
        for (i, c) in r.iter().enumerate() {
            w[i] = w[i].max(c.chars().count());
        }
    }
    let mut out = String::new();
    for r in rows {
        let mut line = String::from("    ");
        for (i, c) in r.iter().enumerate() {
            line.push_str(c);
            if i + 1 < r.len() {
                line.push_str(&" ".repeat(w[i] - c.chars().count() + 2));
            }
        }
        out.push_str(line.trim_end());
        out.push('\n');
    }
    out
}

fn member_name(names: &[String], m: usize) -> String {
    names
        .get(m)
        .cloned()
        .unwrap_or_else(|| format!("part #{m}"))
}

/// The report of one ride plus its diagnostics.
fn report_ride(
    design: &Design,
    names: &[String],
    rm: &RideMotion,
    diags: &mut Vec<Diagnostic>,
) -> String {
    let mut out = String::new();
    let spec = &design.rides[rm.ride];
    let s = &rm.setup;
    let n = s.links.len();
    let kinds: Vec<String> = rm
        .kinds
        .iter()
        .map(|k| {
            let ls: Vec<String> = k.links.iter().map(|l| l.to_string()).collect();
            format!("{}: links {}", k.name, ls.join(", "))
        })
        .collect();
    out.push_str(&format!(
        "MOTION: ride #{} — {n} links, pitch {} mm, track {} ({} mm path); kinds {}\n",
        rm.ride,
        mm(s.chain.pitch),
        member_name(names, s.track_member),
        mm(s.route.length()),
        kinds.join("; ")
    ));
    let kind_name = |k: usize| {
        rm.kinds
            .get(k)
            .map(|x| x.name.clone())
            .unwrap_or_else(|| format!("K{}", k + 1))
    };
    let tspan = spec.tensioner.as_ref().map(|t| t.span).unwrap_or(spec.span);
    let m = match &rm.motion {
        Ok(m) => m,
        Err(e) => {
            out.push_str(&format!("  motion: NOT CHECKED — {e}\n"));
            let mut d =
                datum_core::ride::route_error_diag(e, spec, tspan, "during the circulation");
            d.code = Some("E0758".to_string());
            diags.push(d);
            return out;
        }
    };
    out.push_str(&span_line(rm.span, m));
    out.push_str(&format!(
        "  samples: {}{}\n",
        m.samples,
        if m.refinement_capped {
            " (refinement capped: some bounds stay open)"
        } else {
            ""
        }
    ));
    // Joint ranges.
    if m.ranges.is_empty() {
        out.push_str("  joint ranges: no retained joints to check\n");
    } else {
        out.push_str("  joint ranges (in each joint's own frame; certified over the span):\n");
        let mut rows = vec![vec![
            "pair".to_string(),
            "DOF".into(),
            "range".into(),
            "worst sampled".into(),
            "at".into(),
            "certified".into(),
            "verdict".into(),
        ]];
        for r in &m.ranges {
            for (meas, d) in &r.measures {
                let (v, joint, phase) = worst_cell(d);
                rows.push(vec![
                    format!("{}→{}", kind_name(r.prev), kind_name(r.next)),
                    meas.name().to_string(),
                    range_cell(d.limits),
                    deg(v),
                    format!("joint {joint}, phase {} mm", mm(phase)),
                    bound_cell(d),
                    verdict_tag(d.verdict).to_string(),
                ]);
                let pair_text = |j: usize| {
                    format!(
                        "links {} and {j} ({} / {})",
                        (j + n - 1) % n,
                        member_name(names, s.links[(j + n - 1) % n]),
                        member_name(names, s.links[j])
                    )
                };
                let conn_span = |j: usize| {
                    s.joints
                        .get(j)
                        .and_then(|rj| design.connectors.get(rj.connector))
                        .map(|c| c.span)
                        .unwrap_or(spec.span)
                };
                match d.verdict {
                    Verdict::Fail => diags.push(
                        Diagnostic::error(
                            format!(
                                "the joint between {} reaches {} {} at phase {} mm of the \
                                 circulation, outside its operating range ({} {}): the track \
                                 bends the chain more than the joint allows there — widen the \
                                 joint's range, shorten the pitch, or ease that bend",
                                pair_text(joint),
                                meas.name(),
                                deg(v),
                                mm(phase),
                                meas.name(),
                                range_cell(d.limits)
                            ),
                            conn_span(joint),
                        )
                        .with_code("E0757"),
                    ),
                    Verdict::Indeterminate => diags.push(
                        Diagnostic::warning(
                            format!(
                                "the {} of the {}→{} joints could not be certified within their \
                                 range ({}) over the span: sampled worst {} (joint {joint}, \
                                 phase {} mm) but the certified bound is {}{}",
                                meas.name(),
                                kind_name(r.prev),
                                kind_name(r.next),
                                range_cell(d.limits),
                                deg(v),
                                mm(phase),
                                bound_cell(d),
                                if m.refinement_capped {
                                    " (refinement capped)"
                                } else {
                                    ""
                                }
                            ),
                            conn_span(joint),
                        )
                        .with_code("W0750"),
                    ),
                    Verdict::Pass => {}
                }
            }
        }
        out.push_str(&table(&rows));
    }
    // Tensioner.
    let t = &m.tension;
    match &spec.tensioner {
        Some(ts) => {
            out.push_str(&format!(
                "  tensioner: closing travel sampled {}..{} mm (at phases {} / {} mm), certified \
                 {}..{} mm within the travel {}..{} mm — slack {} mm below, {} mm above\n",
                mm(t.min),
                mm(t.max),
                mm(t.phase_at_min),
                mm(t.phase_at_max),
                mm(t.bound_min),
                mm(t.bound_max),
                mm(ts.travel.0),
                mm(ts.travel.1),
                mm(t.slack_below),
                mm(t.slack_above)
            ));
            if t.slack_below < 0.0 || t.slack_above < 0.0 {
                diags.push(
                    Diagnostic::warning(
                        format!(
                            "the tensioner's certified closing travel {}..{} mm reaches past its \
                             travel {}..{} mm between samples: the loop may not close there — \
                             extend the travel",
                            mm(t.bound_min),
                            mm(t.bound_max),
                            mm(ts.travel.0),
                            mm(ts.travel.1)
                        ),
                        ts.span,
                    )
                    .with_code("W0750"),
                );
            }
        }
        None => out.push_str(&format!(
            "  tensioner: none — the bare loop closes within {} mm\n",
            mm(t.bound_max.abs().max(t.bound_min.abs()))
        )),
    }
    // Deviation.
    let devs: Vec<String> = m
        .deviation
        .iter()
        .map(|d| {
            format!(
                "{} ≤ {} mm (sampled {} mm, link {} at phase {} mm)",
                kind_name(d.kind),
                mm(d.bound),
                mm(d.sampled),
                d.link,
                mm(d.phase)
            )
        })
        .collect();
    out.push_str(&format!("  chord deviation: {}\n", devs.join("; ")));
    // Clearance.
    if let Some(c) = &rm.clearance {
        out.push_str(&clearance_lines(design, names, rm, c, diags));
    }
    out.push_str(&format!(
        "  verdict: {}\n",
        match rm.status() {
            Status::Pass => "PASS",
            Status::Fail => "FAIL",
            Status::Indeterminate => "INDETERMINATE",
        }
    ));
    out
}

fn span_line(span: MotionSpan, m: &MotionReport) -> String {
    let len = m.phase_end - m.phase_start;
    match span {
        MotionSpan::PatternPeriod => format!(
            "  span: the link pattern's period, phase {}..{} mm ({} mm; a proven period: every \
             configuration of the circulation repeats in it)\n",
            mm(m.phase_start),
            mm(m.phase_end),
            mm(len)
        ),
        _ => format!(
            "  span: a complete circulation, phase {}..{} mm ({} mm)\n",
            mm(m.phase_start),
            mm(m.phase_end),
            mm(len)
        ),
    }
}

fn clearance_lines(
    design: &Design,
    names: &[String],
    rm: &RideMotion,
    c: &ClearanceReport,
    diags: &mut Vec<Diagnostic>,
) -> String {
    let spec = &design.rides[rm.ride];
    let mut out = String::new();
    if let Some(why) = &c.unavailable {
        out.push_str(&format!("  clearance: NOT MEASURED — {why}\n"));
        diags.push(
            Diagnostic::warning(
                format!("the ride's clearance could not be measured: {why}"),
                spec.span,
            )
            .with_code("W0750"),
        );
        return out;
    }
    let (pass, fail, ind) =
        c.pairs
            .iter()
            .filter(|x| x.contact.is_none())
            .fold((0, 0, 0), |(p, f, i), x| match x.status {
                Status::Pass => (p + 1, f, i),
                Status::Fail => (p, f + 1, i),
                Status::Indeterminate => (p, f, i + 1),
            });
    let closest = c
        .pairs
        .iter()
        .filter(|p| p.status == Status::Pass && p.contact.is_none() && p.min_sampled.is_finite())
        .min_by(|a, b| a.min_sampled.total_cmp(&b.min_sampled));
    out.push_str(&format!(
        "  clearance: {} pairs — {pass} proven clear{}, {fail} colliding, {ind} undecided; {} \
         samples, {} kernel calls{}\n",
        c.pairs.iter().filter(|x| x.contact.is_none()).count(),
        closest
            .map(|p| format!(
                " (closest: {} / {}, certified ≥ {} mm, sampled {} mm at phase {} mm)",
                member_name(names, p.a),
                member_name(names, p.b),
                mm(p.bound),
                mm(p.min_sampled),
                mm(p.phase)
            ))
            .unwrap_or_default(),
        c.samples,
        c.kernel_calls,
        if c.capped { " (refinement capped)" } else { "" }
    ));
    for p in c.pairs.iter().filter(|p| p.contact.is_some()) {
        let v = p.contact.unwrap_or(0.0);
        let tag = match p.status {
            Status::Pass => "no interference",
            Status::Fail => "RUNS INTO it",
            Status::Indeterminate => "not measured everywhere",
        };
        out.push_str(&format!(
            "  designed contact {} on {}: {tag} along the motion (largest overlap {} mm³ at phase \
             {} mm; sampled — the seat slides / turns)\n",
            member_name(names, p.a),
            member_name(names, p.b),
            mm(v),
            mm(p.phase)
        ));
        match p.status {
            Status::Fail => diags.push(
                Diagnostic::error(
                    format!(
                        "{} runs into {} at phase {} mm of the circulation ({} mm³ of overlap): \
                         the part slides (tensioner) / turns (wheel) on its seat and meets the \
                         rest of its support there — give the travel room (move the stop, \
                         shorten the tensioner travel)",
                        member_name(names, p.a),
                        member_name(names, p.b),
                        mm(p.phase),
                        mm(v)
                    ),
                    spec.span,
                )
                .with_code("E0759"),
            ),
            Status::Indeterminate => diags.push(
                Diagnostic::warning(
                    format!(
                        "the designed contact of {} on {} could not be measured along the motion",
                        member_name(names, p.a),
                        member_name(names, p.b)
                    ),
                    spec.span,
                )
                .with_code("W0750"),
            ),
            Status::Pass => {}
        }
    }
    for w in &c.wheels {
        out.push_str(&format!(
            "  wheel {}: turns {} per pitch ({} over the span, {}); {}\n",
            member_name(names, w.member),
            deg(w.tooth),
            deg(w.period_turn),
            if w.sign > 0.0 {
                "counter-clockwise about +axis"
            } else {
                "clockwise about +axis"
            },
            match w.symmetric {
                Some(true) => "symmetric under that turn: checked over the pattern period",
                Some(false) => {
                    "NOT symmetric under the pattern period's turn: its pairs were checked over \
                     the complete circulation"
                }
                None => "checked over the complete circulation",
            }
        ));
    }
    let wheel_of = |m: usize| {
        rm.setup
            .wheels
            .iter()
            .find(|w| w.member == m)
            .map(|w| (w, spec.wheels.get(w.wheel)))
    };
    for p in c.pairs.iter().filter(|p| p.contact.is_none()) {
        match p.status {
            Status::Fail => {
                out.push_str(&format!(
                    "    COLLIDES: {} / {} at phase {} mm (distance {} mm)\n",
                    member_name(names, p.a),
                    member_name(names, p.b),
                    mm(p.phase),
                    mm(p.min_sampled.max(0.0))
                ));
                let wheel = wheel_of(p.a).or_else(|| wheel_of(p.b));
                let (hint, at) = match wheel {
                    Some((ws, w)) => (
                        format!(
                            " — a wheel must MESH the chain: its pitch radius ({} mm) is the radius \
                             the path wraps it at, and its teeth sit one tooth angle apart, \
                             2·asin(pitch / 2R) = {} (i.e. 360° / tooth count), phased between \
                             the links at the build phase",
                            mm(ws.radius),
                            deg(ws.tooth)
                        ),
                        w.map(|w| w.span).unwrap_or(spec.span),
                    ),
                    None => (
                        " — move the obstacle or reshape the part".to_string(),
                        spec.span,
                    ),
                };
                diags.push(
                    Diagnostic::error(
                        format!(
                            "{} hits {} at phase {} mm of the circulation (distance {} mm): \
                             it is clear at the build phase, but not everywhere the chain goes\
                             {hint}",
                            member_name(names, p.a),
                            member_name(names, p.b),
                            mm(p.phase),
                            mm(p.min_sampled.max(0.0))
                        ),
                        at,
                    )
                    .with_code("E0759"),
                );
            }
            Status::Indeterminate => {
                out.push_str(&format!(
                    "    UNDECIDED: {} / {} — sampled ≥ {} mm (phase {} mm), not certified \
                     between samples\n",
                    member_name(names, p.a),
                    member_name(names, p.b),
                    mm(p.min_sampled),
                    mm(p.phase)
                ));
                diags.push(
                    Diagnostic::warning(
                        format!(
                            "the clearance of {} / {} could not be certified over the \
                             circulation (sampled ≥ {} mm at phase {} mm){}",
                            member_name(names, p.a),
                            member_name(names, p.b),
                            mm(p.min_sampled),
                            mm(p.phase),
                            if c.capped {
                                " — refinement capped"
                            } else {
                                ""
                            }
                        ),
                        spec.span,
                    )
                    .with_code("W0750"),
                );
            }
            Status::Pass => {}
        }
    }
    out
}

/// Run the motion check of every ride of `design` (see the module docs), print the report,
/// the diagnostics and the timings, and return the verdict.
pub fn run_motion(
    design: &Design,
    graph: &AssemblyGraph,
    source: &SourceMap,
    backend: &mut impl datum_core::geom::GeometryBackend,
) -> Status {
    if design.rides.is_empty() {
        println!("OK: no rides to simulate (define one with `ride(...)`)");
        return Status::Pass;
    }
    let names = datum_core::assembly::member_display_names(design, graph);
    let results = datum_core::ride_motion::check_rides(design, graph, backend);
    let mut diags: Vec<Diagnostic> = Vec::new();
    let mut status = Status::Pass;
    let mut timings = Vec::new();
    for (r, res) in results.iter().enumerate() {
        match res {
            Ok(rm) => {
                print!("{}", report_ride(design, &names, rm, &mut diags));
                status = datum_core::joint::worst(status, rm.status());
                timings.push(format!(
                    "  ride #{r}: motion {:.3} s, clearance {:.3} s",
                    rm.timings.motion, rm.timings.clearance
                ));
            }
            Err(d) => {
                println!("MOTION: ride #{r} — NOT CHECKED ({})", d.message);
                diags.push(d.clone());
                status = Status::Fail;
            }
        }
    }
    if !diags.is_empty() {
        eprint!("{}", render_all_mapped(&diags, source));
    }
    println!(
        "motion: {} ride(s) — {}",
        results.len(),
        match status {
            Status::Pass => "every joint in range, the loop closes and every body clears over the whole circulation",
            Status::Fail => "FAILED",
            Status::Indeterminate => "INDETERMINATE (a bound could not be certified)",
        }
    );
    println!("timings (wall clock; not part of the deterministic report above):");
    for t in timings {
        println!("{t}");
    }
    status
}
