//! Phase 2: every IR number has exactly one binding, and the perturbation check finds
//! no binding that is wrong.

use super::*;
use crate::pipeline::CompileInput;
use std::path::{Path, PathBuf};

fn workspace() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Every `.datum` file and module directory under `dir` (recursively), sorted.
fn inputs_under(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut work = vec![dir.to_path_buf()];
    while let Some(dir) = work.pop() {
        let Ok(rd) = std::fs::read_dir(&dir) else {
            continue;
        };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                out.push(p.clone());
                work.push(p);
            } else if p.extension().is_some_and(|x| x == "datum") {
                out.push(p);
            }
        }
    }
    out.sort();
    out
}

/// The corpus: every example and every accepted golden fixture.
fn corpus() -> Vec<PathBuf> {
    let mut out = inputs_under(&workspace().join("examples"));
    out.extend(inputs_under(
        &workspace().join("crates/datum-cli/tests/golden/positive"),
    ));
    out
}

/// Every function of `path` that `datum configure` can run without a pin: all its
/// parameters are numbers of a named dimension and none is required (`main` included).
fn configurable_fns(path: &Path) -> Vec<String> {
    let loaded = crate::module::load(path);
    if loaded.has_errors() {
        return Vec::new();
    }
    loaded
        .program
        .iter()
        .filter_map(|item| match item {
            crate::ast::Item::Fn(f) => Some(f.name.node.clone()),
            _ => None,
        })
        .filter(|name| {
            crate::configure::discover_args(&loaded.program, name)
                .is_ok_and(|m| !m.rows.iter().any(|r| r.is_required()))
        })
        .collect()
}

/// Every (input, function) of the corpus whose parametric compile succeeds.
fn compiled_corpus() -> Vec<(PathBuf, String, ParametricCompile)> {
    let mut out = Vec::new();
    for path in corpus() {
        for f in configurable_fns(&path) {
            let r = compile_parametric(CompileInput::Path(&path), Some(&f), &BTreeMap::new());
            if r.design.is_some() {
                out.push((path.clone(), f, r));
            }
        }
    }
    out
}

#[test]
fn every_ir_number_of_the_corpus_has_exactly_one_binding() {
    let mut problems = Vec::new();
    let mut runs = 0;
    let mut slots = 0;
    for (path, f, r) in compiled_corpus() {
        let design = r.design.as_ref().unwrap();
        let c = coverage(design);
        slots += ir_numbers(design).len();
        runs += 1;
        if !c.is_complete() {
            let show = |v: &[Slot]| {
                v.iter()
                    .take(6)
                    .map(|s| s.describe(design))
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            problems.push(format!(
                "{} :: {f}: unbound [{}] duplicate [{}] stray [{}]",
                path.display(),
                show(&c.unbound),
                show(&c.duplicate),
                show(&c.stray)
            ));
        }
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
    assert!(runs > 100, "only {runs} configurable functions compiled");
    assert!(slots > 1000, "only {slots} slots");
}

#[test]
fn the_perturbation_check_finds_no_mismatch_in_the_corpus() {
    let mut problems = Vec::new();
    let mut runs = 0;
    let mut checked_params = 0;
    for path in corpus() {
        for f in configurable_fns(&path) {
            let rep = check_bindings(CompileInput::Path(&path), Some(&f), &BTreeMap::new());
            if rep.function.is_none() {
                continue;
            }
            runs += 1;
            checked_params += rep.params.iter().filter(|p| p.step.is_some()).count();
            if rep.has_internal_errors() {
                let msgs: Vec<String> = rep
                    .diagnostics
                    .iter()
                    .filter(|d| d.code.as_deref() != Some("W0901"))
                    .take(4)
                    .map(|d| d.message.clone())
                    .collect();
                problems.push(format!("{} :: {f}: {}", path.display(), msgs.join(" | ")));
            }
            if std::env::var_os("DATUM_PARAM_STATS").is_some() {
                let rel = path.strip_prefix(workspace()).unwrap_or(&path);
                eprintln!(
                    "STATS {} :: {f} slots={} tracked={} const={} untracked={} frozen={} \
                     structural={:?} counts={}",
                    rel.display(),
                    rep.slots,
                    rep.tracked,
                    rep.constant,
                    rep.untracked,
                    rep.frozen.len(),
                    rep.structural
                        .iter()
                        .map(|s| s.name.as_str())
                        .collect::<Vec<_>>(),
                    rep.counts.len()
                );
                for d in &rep.diagnostics {
                    eprintln!("    {}: {}", d.code.as_deref().unwrap_or(""), d.message);
                }
                for s in &rep.structural {
                    eprintln!("    structural {}: {:?}", s.name, s.reasons);
                }
            }
        }
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
    assert!(runs > 100, "only {runs} functions checked");
    assert!(
        checked_params > 100,
        "only {checked_params} parameters moved"
    );
}

/// The perturbation check of `f` in `src`, which must compile and find no internal
/// error.
fn report(src: &str, f: &str) -> DependencyReport {
    let r = check_bindings(CompileInput::Source(src), Some(f), &BTreeMap::new());
    assert!(r.function.is_some(), "{:#?}", r.diagnostics);
    assert!(!r.has_internal_errors(), "{:#?}", r.diagnostics);
    r
}

/// The frozen slots (printed) with the parameters they depend on.
fn frozen(r: &DependencyReport) -> Vec<(String, Vec<String>)> {
    r.frozen
        .iter()
        .map(|f| (f.slot.to_string(), f.depends_on.clone()))
        .collect()
}

fn names(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| s.to_string()).collect()
}

#[test]
fn a_number_a_builtin_derives_is_frozen_not_silently_dropped() {
    // `center_distance` derives the placement from both gears' pitch diameters.
    let gears = "
fn probe(m: Length = 2mm) -> Solid {
    let g1 = spur_gear(m, 17, 20deg, 5mm);
    let g2 = spur_gear(m, 31, 20deg, 5mm);
    return union(g1, move(g2, center_distance(g1, g2), 0mm, 0mm));
}
";
    let r = report(gears, "probe");
    assert_eq!(frozen(&r), [("#2 dx".to_string(), names(&["m"]))]);
    let f = &r.frozen[0];
    assert!(!f.constant);
    let d = &r.diagnostics[0];
    assert_eq!(d.code.as_deref(), Some("W0901"));
    assert_eq!(d.severity, crate::diag::Severity::Warning);
    assert!(
        d.message
            .starts_with("value translate #2 dx (= 48mm) depends on parameter `m`"),
        "{}",
        d.message
    );
    // The gears' own modules are expressions of `m`; nothing is structural.
    assert_eq!(r.tracked, 2);
    assert!(r.structural.is_empty());

    // `atan2` has no node: the rotation angle it computes is frozen.
    let angle = "
fn probe(w: Length = 10mm) -> Solid {
    return rotate(box(w, 2mm, 2mm), 0, 0, 1, atan2(w, 10mm));
}
";
    let r = report(angle, "probe");
    assert_eq!(frozen(&r), [("#1 angle".to_string(), names(&["w"]))]);

    // A printed thread is built from ordinary shapes whose numbers the builtin derives.
    let thread = "
fn probe(len: Length = 12mm) -> Part {
    let t = printed_thread(8mm, 1.25mm, len);
    t.process = fdm;
    return t;
}
";
    let r = report(thread, "probe");
    assert!(!r.frozen.is_empty());
    assert!(r.frozen.iter().all(|f| f.depends_on == ["len"]));
    assert_eq!(r.tracked, 0);

    // A located interface's mate frame is its locator's construction frame: read from a
    // `move` whose offset a builtin derived, it is derived too.
    let located = "
struct Pad { w: Length }
fn probe(t: Length = 3mm, w: Length = 10mm) -> Solid {
    let body = box(60mm, 40mm, t);
    provide(body.pad_spot, Pad { w: w }, move(box(10mm, 10mm, 1mm), 40mm, 26mm, hypot(t, 0mm)));
    return body;
}
";
    let r = report(located, "probe");
    let f = frozen(&r);
    assert!(
        f.contains(&("#0 frame origin z".to_string(), names(&["t"]))),
        "{f:?}"
    );
}

// Value: protects=a located interface's mate frame follows its locator's tracked `move` /
// `rotate` numbers (no W0901 for `frame origin ← t`), every frame number bound exactly once
// and verified by the perturbation check (a rotation by a parametric angle included);
// fails_when=provide binds the frame untracked again, or a tracked frame number mispredicts
// a re-run (E0902); why_new=Phase 6 (joints need the frames as expressions); seam=none;
// no_claim=frames of the joint builders (`ball_joint`, rides: derived, untracked)
#[test]
fn a_located_frame_follows_its_locator() {
    let src = "
struct Pad { w: Length }
fn probe(t: Length = 3mm, x: Length = 40mm, a: Angle = 30deg) -> Solid {
    let body = box(60mm, 40mm, t);
    provide(body.pad_spot, Pad { w: 1mm }, move(box(10mm, 10mm, 1mm), x / 2, 26mm, t));
    provide(body.side, Pad { w: 1mm }, move(rotate(cylinder(2mm, 1mm, datum_z()), 1, 0, 0, a), x, 0mm, t / 2));
    return body;
}
";
    let r = report(src, "probe");
    assert!(r.frozen.is_empty(), "{:?}", frozen(&r));
    let c = compile_parametric(CompileInput::Source(src), Some("probe"), &BTreeMap::new());
    let design = c.design.as_ref().expect("compiles");
    assert!(coverage(design).is_complete());
    let rec = design.param.as_ref().expect("a record");
    let sym = |iface: usize, field: slots::InterfaceField| {
        rec.binding_map()
            .get(&Slot::Interface {
                interface: iface,
                field,
            })
            .map(|b| b.sym)
    };
    use slots::{Coord, InterfaceField as F};
    // Origin x of the first frame is `x / 2`, z is `t`; the rotation is constant.
    let Some(Sym::Tracked(ox)) = sym(0, F::FrameOrigin(Coord::X)) else {
        panic!("origin x untracked")
    };
    assert_eq!(rec.arena.display(ox), "x / 2");
    assert!(matches!(
        sym(0, F::FrameOrigin(Coord::Z)),
        Some(Sym::Tracked(_))
    ));
    assert_eq!(
        sym(0, F::FrameRotation { row: 0, col: 0 }),
        Some(Sym::Const)
    );
    // The second frame turns with `a` about +X: its rotation is tracked.
    for (row, col) in [(1, 1), (1, 2), (2, 1), (2, 2)] {
        assert!(
            matches!(sym(1, F::FrameRotation { row, col }), Some(Sym::Tracked(_))),
            "rotation {row} {col}"
        );
    }
    // `cos a + 1 · 1 · (1 − cos a)`: Rodrigues' formula, term for term (1 at every `a`).
    let Some(Sym::Tracked(r00)) = sym(1, F::FrameRotation { row: 0, col: 0 }) else {
        panic!("rotation 0 0")
    };
    let at = BTreeMap::from([("a".to_string(), Quantity::rad(1.1))]);
    let v = rec.arena.evaluate(r00, &at).expect("evaluates").value;
    assert!((v - 1.0).abs() < 1e-15, "{v}");
}

#[test]
fn a_bound_argument_is_tracked_not_frozen() {
    let src = "
fn probe(d: Length = 20mm, h: Length = 8mm) -> Solid {
    let axis = datum_z();
    return bore_hole(cylinder(d, h, axis), d / 2, axis);
}
";
    let r = report(src, "probe");
    assert!(r.frozen.is_empty(), "{:?}", r.frozen);
    assert_eq!((r.slots, r.tracked, r.constant, r.untracked), (3, 3, 0, 0));
    assert!(r.params.iter().all(|p| p.step.is_some()));
}

#[test]
fn a_pattern_count_is_a_parametric_count_and_a_loop_bound_stays_structural() {
    let src = "
fn probe(n: Count = 4, s: Length = 5mm, k: Count = 3) -> Solid {
    let axis = datum_z();
    let pegs = linear_pattern(cylinder(2mm, 3mm, axis), n, s, axis);
    for i in 0..k {
        require(s * i < 100mm);
    }
    return pegs;
}
";
    let r = report(src, "probe");
    let counts: Vec<(String, Vec<String>)> = r
        .counts
        .iter()
        .map(|c| (c.slot.to_string(), c.reads.clone()))
        .collect();
    assert_eq!(counts, [("#2 count".to_string(), names(&["n"]))]);
    let structural: Vec<(&str, Vec<check::StructuralReason>)> = r
        .structural
        .iter()
        .map(|s| (s.name.as_str(), s.reasons.clone()))
        .collect();
    assert_eq!(
        structural,
        [(
            "k",
            vec![
                check::StructuralReason::Recorded,
                check::StructuralReason::GuardFlip
            ]
        )]
    );
    let n = r.params.iter().find(|p| p.name == "n").unwrap();
    assert_eq!(n.step, Some(1.0));
    let k = r.params.iter().find(|p| p.name == "k").unwrap();
    assert_eq!(k.step, None);
}

#[test]
fn the_dependency_report_is_deterministic() {
    for name in [
        "glued_assembly.datum",
        "panel_mount_nut.datum",
        "bolt_circle.datum",
    ] {
        let path = workspace().join("examples").join(name);
        let a = check_bindings(CompileInput::Path(&path), None, &BTreeMap::new());
        let b = check_bindings(CompileInput::Path(&path), None, &BTreeMap::new());
        assert!(a.function.is_some(), "{name}: {:#?}", a.diagnostics);
        assert_eq!(a, b, "{name}");
        assert_eq!(format!("{a:?}"), format!("{b:?}"));
    }
}

#[test]
fn a_mismatch_and_a_missing_binding_are_internal_errors() {
    let path = workspace().join("examples/box_plate.datum");
    let r = compile_parametric(CompileInput::Path(&path), None, &BTreeMap::new());
    let design = r.design.unwrap();
    let rec = design.param.as_ref().unwrap();
    let b = &rec.bindings[0];
    let m = check::Mismatch {
        slot: b.slot.clone(),
        param: "w".to_string(),
        expr: "w".to_string(),
        predicted: Ok(Quantity::mm(1.0)),
        actual: Quantity::mm(2.0),
        span: b.span,
    };
    let d = m.diagnostic(&design);
    assert_eq!(d.code.as_deref(), Some("E0902"));
    assert_eq!(d.severity, crate::diag::Severity::Error);
    let mut broken = design.clone();
    broken.param.as_mut().unwrap().bindings.remove(0);
    let c = coverage(&broken);
    assert_eq!(c.unbound, std::slice::from_ref(&b.slot));
    let ds = check::coverage_diagnostics(&c, &broken);
    assert_eq!(ds.len(), 1);
    assert_eq!(ds[0].code.as_deref(), Some("E0903"));
}

// Value: protects=a located interface whose frame follows parameters is ONE W0901 listing
// its frozen fields and the parameters each group depends on, while the report keeps every
// slot; fails_when=one warning per frame number comes back (the noise of located connector
// frames) or a field / parameter goes missing from the message; why_new=W0901 was one line
// per slot; seam=check_bindings / frozen_diagnostics; no_claim=the lowering's own W0901s
// (datum-param lower tests)
#[test]
fn a_located_frame_is_one_w0901_per_interface() {
    // The frame follows its locator's tracked numbers (the turn); offsets a builtin derives
    // (`hypot`) are frozen, and so are the frame origin's coordinates they give.
    let src = "
struct Seat { d: Length }
fn probe(h: Length = 5mm, w: Length = 10mm) -> Solid {
    let body = box(20mm, 20mm, h);
    let loc = move(rotate(cylinder(2mm, 1mm, datum_z()), 1, 0, 0, 30deg), hypot(w, 0mm), 10mm, hypot(h, 0mm));
    provide(body.seat, Seat { d: 2mm }, loc);
    return body;
}
";
    let r = report(src, "probe");
    let frame: Vec<(String, Vec<String>)> = frozen(&r)
        .into_iter()
        .filter(|(s, _)| s.contains("frame"))
        .collect();
    assert_eq!(
        frame,
        [
            ("#0 frame origin x".to_string(), names(&["w"])),
            ("#0 frame origin z".to_string(), names(&["h"])),
        ]
    );
    let w: Vec<&crate::diag::Diagnostic> = r
        .diagnostics
        .iter()
        .filter(|d| d.code.as_deref() == Some("W0901") && d.message.contains("interface #0"))
        .collect();
    assert_eq!(w.len(), 1, "{w:#?}");
    let m = &w[0].message;
    assert!(
        m.starts_with("2 values of interface #0 depend on parameters ")
            && m.contains("frame origin x (= 10mm) on `w`")
            && m.contains("frame origin z (= 5mm) on `h`"),
        "{m}"
    );
    // Deterministic.
    assert_eq!(report(src, "probe").diagnostics, r.diagnostics);
}

// Value: protects=a segment path's authored numbers follow their parameters into an export;
// fails_when=the builtin derives its numbers again (every one frozen, W0901) or binds two of
// them the wrong way round; why_new=issue #40; seam=none; no_claim=what an exporter does with
// them
#[test]
fn a_segment_path_follows_the_parameters_of_its_segments() {
    let r = report(
        "
fn probe(l: Length = 20mm, r: Length = 50mm, a: Angle = 40deg, t: Length = 5mm, z: Length = 3mm, h: Angle = 10deg) -> Solid {
    let p = segment_path((l, 0mm, z), h, [path_line(l), path_turn(r, a, t), path_bend(2 * r, a / 2), path_line(l)]);
    return sweep(circle_profile(4mm), p);
}
",
        "probe",
    );
    assert!(frozen(&r).is_empty(), "{:?}", frozen(&r));
    // The start's x and z, the heading, two lines, the turn's three numbers and the bend's two.
    assert_eq!(r.tracked, 10);
}

// Value: protects=a text names every parameter behind its letters, also where the printed number
// hides a small step, and none of them turns structural for it; fails_when=the dependence is read
// from the letters, or their outline counts as the design's structure; seam=check_bindings;
// no_claim=the W0910 of the export
#[test]
fn a_text_names_the_parameters_behind_its_letters() {
    let behind = |text: &str| -> Vec<Vec<String>> {
        let src = format!(
            "fn probe(d: Length = 8mm, h: Length = 5mm, w: Length = 40mm) -> Solid {{
                 return cut(box(w, d, h), extrude({text}, 1mm, datum_z()));
             }}"
        );
        let r = report(&src, "probe");
        assert!(r.structural.is_empty(), "{text}: {:?}", r.structural);
        assert!(r.frozen.is_empty(), "{text}: {:?}", r.frozen);
        r.texts.into_iter().map(|t| t.depends_on).collect()
    };
    assert_eq!(behind(r#"text_profile(label("M", 6), 5mm)"#), [[""; 0]; 0]);
    // `0.315in` before the step and after it.
    let inch = r#"text_profile(label(d / 25.4mm, "in"), 5mm)"#;
    assert_eq!(behind(inch), [["d"]]);
    let sizes = r#"text_profile(label("w", w), h, stroke: d / 16)"#;
    assert_eq!(behind(sizes), [["d", "h", "w"]]);
    // No expression records `atan2`: its value tells, unrounded.
    let angle = r#"text_profile(label(atan2(w, 1mm) / 100rad), 5mm)"#;
    assert_eq!(behind(angle), [["w"]]);
}

// Value: protects=a number made from a `text_width` names every parameter behind the text, also where
// the printed number hides a small step, and only the numbers that hold a width do; fails_when=the
// dependence is read from the width, which stays the same, and an export keeps an old size without a
// word; why_new=a width goes on through any arithmetic; seam=check_bindings; no_claim=the lowering
#[test]
fn a_number_made_from_a_width_names_the_parameters_behind_the_text() {
    let check = |body: &str| {
        let src = format!(
            "fn probe(d: Length = 8mm, h: Length = 5mm, w: Length = 40mm) -> Solid {{
                 // `0.315in` before a step of `d` and after it.
                 let inch = label(d / 25.4mm, \"in\");
                 {body}
             }}"
        );
        report(&src, "probe")
    };
    let codes = |r: &DependencyReport| -> Vec<String> {
        let codes = r.diagnostics.iter().filter_map(|d| d.code.clone());
        codes.collect()
    };
    let r = check("return box(2 * text_width(inch, 5mm) + 4mm, w, d);");
    assert_eq!(frozen(&r), [("#0 dx".to_string(), names(&["d"]))]);
    assert!(r.frozen[0].text_width && r.structural.is_empty());
    assert_eq!(codes(&r), ["W0910"]);
    let message = &r.diagnostics[0].message;
    assert!(
        message.starts_with("value box #0 dx (= ")
            && message.ends_with(
                "holds the width of a text with the letters it has now: it does not follow \
                 parameter `d` — a change of it needs a re-export"
            ),
        "{message}"
    );
    // The size of the letters counts too, and one that shows in the width is said the same way.
    let r = check("let a = text_width(inch, h); return box(a, a + w, text_width(label(w), 5mm));");
    let want = [
        ("#0 dx", &["d", "h"][..]),
        ("#0 dy", &["d", "h", "w"]),
        ("#0 dz", &["w"]),
    ];
    let want: Vec<_> = want
        .iter()
        .map(|(s, n)| (s.to_string(), names(n)))
        .collect();
    assert_eq!(frozen(&r), want);
    assert_eq!(codes(&r), ["W0910"]);
    assert!(r.diagnostics[0].message.starts_with("3 values of box #0: "));

    // A width that no number holds says nothing, and is known to be measured.
    let r = check("require(text_width(inch, 5mm) <= w); return box(w, d, h);");
    assert_eq!((codes(&r).len(), r.structural.len()), (0, 0), "{r:?}");
    assert_eq!(r.measured, ["d"]);
    // The width of a text printed in another text.
    let r = check(
        "let size = label(text_width(inch, 5mm));
         return cut(box(w, d, h), extrude(text_profile(size, 5mm), 1mm, datum_z()));",
    );
    let behind: Vec<_> = r.texts.into_iter().map(|t| t.depends_on).collect();
    assert_eq!(behind, [["d"]]);
    // A decision that no width near this one takes: the parameter is held at its value.
    let r = check(
        "require(text_width(inch, 5mm) == text_width(\"0.315in\", 5mm)); return box(w, d, h);",
    );
    assert_eq!(r.structural.len(), 1);
    assert_eq!(r.structural[0].name, "d");
    assert_eq!(
        r.structural[0].reasons,
        [check::StructuralReason::GuardFlip]
    );
}

// Value: protects=a condition on the width of a text is kept with that width as a constant and
// marked, while a number made from the same width stays untracked; fails_when=the condition is lost
// (a W0912 for every label with a guard) or a number of the design holds an old width as if it
// followed; seam=compile_parametric; no_claim=Fusion's check of it
#[test]
fn a_condition_on_the_width_of_a_text_holds_the_width() {
    let src = "fn probe(d: Length = 8mm, w: Length = 40mm) -> Solid {
        let wide = text_width(label(d), 5mm) + 4mm;
        require(wide <= w - 6mm);
        require(d <= w);
        return box(wide + w, d, 3mm);
    }";
    let none = BTreeMap::new();
    let r = super::compile_parametric(CompileInput::Source(src), Some("probe"), &none);
    let rec = r.record().expect("a record");
    let shown = |g: &super::Guard| {
        (
            g.cond.expect("a condition").display(&rec.arena),
            g.text_width,
        )
    };
    let guards: Vec<(String, bool)> = rec.guards.iter().map(shown).collect();
    let [(text, true), (plain, false)] = &guards[..] else {
        panic!("{guards:?}")
    };
    assert!(text.ends_with("mm + 4mm <= w - 6mm"), "{text}");
    assert_eq!(plain, "d <= w");
    let dx = rec.bindings.iter().find(|b| b.slot.to_string() == "#0 dx");
    assert_eq!(dx.expect("the box").sym, Sym::Untracked);
}
