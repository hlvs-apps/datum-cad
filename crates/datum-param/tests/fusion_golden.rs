//! Golden snapshots of the Fusion writer: every hand-built model of `tests/models` emits
//! byte-for-byte the script in `tests/golden/fusion/<case>.ts` (and, where the case has an
//! acceptance parameter change, `<case>.set.ts`). These files are what the acceptance runs
//! in real Fusion execute (the procedure: docs/targets/MODEL.md, "Acceptance").
//!
//! Re-bless after an intended change: `DATUM_PARAM_BLESS=1 cargo test -p datum-param`.

mod models;

use std::collections::BTreeMap;
use std::path::PathBuf;

use datum_param::model::*;
use datum_param::target::{EmitError, EmitOptions, ParamTarget, Scope};
use datum_param::targets::fusion::{set_parameters_script, FusionTarget};

fn golden_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/golden/fusion")
}

fn check(file: &str, actual: &str) -> Result<(), String> {
    let path = golden_dir().join(file);
    if std::env::var_os("DATUM_PARAM_BLESS").is_some() {
        std::fs::create_dir_all(golden_dir()).map_err(|e| e.to_string())?;
        std::fs::write(&path, actual).map_err(|e| e.to_string())?;
        return Ok(());
    }
    let expected = std::fs::read_to_string(&path)
        .map_err(|e| format!("{}: {e} (bless with DATUM_PARAM_BLESS=1)", path.display()))?;
    if expected != actual {
        let line = expected
            .lines()
            .zip(actual.lines())
            .position(|(a, b)| a != b)
            .map(|i| i + 1)
            .unwrap_or(expected.lines().count().min(actual.lines().count()) + 1);
        return Err(format!("{file} differs from the golden at line {line} (bless with DATUM_PARAM_BLESS=1 if intended)"));
    }
    Ok(())
}

fn emit(model: &ParamModel, stem: &str, scope: Scope) -> String {
    let files = FusionTarget
        .emit(
            model,
            &EmitOptions {
                stem: stem.to_string(),
                scope,
                report: true,
                parameters: None,
            },
        )
        .unwrap_or_else(|e| panic!("{stem}: {e}"));
    assert_eq!(files.len(), 1);
    assert_eq!(files[0].path, format!("{stem}.ts"));
    files[0].contents.clone()
}

#[test]
fn every_case_matches_its_golden_script() {
    let mut failures = Vec::new();
    for (name, model, scope) in models::cases() {
        let ts = emit(&model, name, scope.clone());
        if let Err(e) = check(&format!("{name}.ts"), &ts) {
            failures.push(e);
        }
        let changes = models::changes(name);
        if !changes.is_empty() {
            let values: BTreeMap<String, Quantity> =
                changes.iter().map(|(n, q)| (n.to_string(), *q)).collect();
            let set = set_parameters_script(&model, &values, &scope, name).unwrap();
            if let Err(e) = check(&format!("{name}.set.ts"), &set) {
                failures.push(e);
            }
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

#[test]
fn emission_is_byte_deterministic() {
    for (name, model, scope) in models::cases() {
        let a = emit(&model, name, scope.clone());
        let b = emit(&model.clone(), name, scope);
        assert_eq!(a, b, "{name}");
    }
}

#[test]
fn scripts_keep_the_inline_contract() {
    for (name, model, scope) in models::cases() {
        let ts = emit(&model, name, scope);
        for line in ts.lines() {
            let l = line.trim_start();
            // No module syntax at the top level, no top-level await, no file system.
            assert!(
                !line.starts_with("import ") && !line.starts_with("export "),
                "{name}: {line}"
            );
            assert!(!line.starts_with("await "), "{name}: {line}");
            assert!(
                !l.contains("fs.") && !l.contains("require("),
                "{name}: {line}"
            );
            // `const` enums are never aliased.
            assert!(
                !(l.starts_with("const ") && l.ends_with("= adsk.fusion.FeatureOperations;")),
                "{name}: {line}"
            );
            // Values are created from strings only (createByReal rounds).
            assert!(!l.contains("createByReal"), "{name}: {line}");
        }
        assert!(ts.contains("adsk.result = JSON.stringify"), "{name}");
        assert!(ts.trim_end().ends_with("run();"), "{name}");
    }
}

#[test]
fn reserved_parameter_names_are_renamed_and_resolved_at_run_time() {
    let ts = emit(&models::probe(), "probe", Scope::Assembly);
    // datum `r` is a unit name in Fusion: statically `r_`, the datum name in the comment
    // (no description: the name and the part it changes) and every expression names `{r}`
    // (resolved through N()).
    assert!(
        ts.contains("param('r', 'r_', '4 mm', 'mm', 'r → probe_plate', 0.4);"),
        "{ts}"
    );
    assert!(ts.contains("'{r}'"), "{ts}");
}

#[test]
fn identical_parts_share_one_component_definition() {
    let ts = emit(&models::pegboard(), "pegboard", Scope::Assembly);
    assert_eq!(ts.matches("addNewComponent(").count(), 2, "{ts}");
    assert_eq!(ts.matches("addExistingComponent(").count(), 1, "{ts}");
    assert!(ts.contains("[0] glued b <-> p1"), "{ts}");
    let nested = emit(&models::nested(), "nested", Scope::Assembly);
    // br (bracket) holds the plate twice; the screw is one purchased definition used twice.
    assert_eq!(nested.matches("addNewComponent(").count(), 4, "{nested}");
    assert_eq!(
        nested.matches("addExistingComponent(").count(),
        2,
        "{nested}"
    );
    assert!(nested.contains("partNumber = 'ISO 4762 M8x40'"), "{nested}");
    assert!(nested.contains("['br/a', [0, 1]]"), "{nested}");
}

// Value: protects=the report labels every body with the member that holds it: MEMBERS
// names occurrences by the id the script itself tags them with, never by Fusion's listing
// order (Fusion lists addNewComponent occurrences before addExistingComponent ones, which
// put `cover`'s bodies under the first screw's name); fails_when=MEMBERS goes back to index
// paths or a tag is missing / on another occurrence; why_new=the acceptance runs found the
// mislabel; seam=the writer's MEMBERS + `tag` lines; no_claim=Fusion's own attribute API
// (the acceptance runs, MODEL.md §6)
#[test]
fn members_find_their_occurrences_by_the_script_s_own_tags() {
    let model = models::nested();
    for (ts, what) in [
        (emit(&model, "nested", Scope::Assembly), "build"),
        (
            set_parameters_script(
                &model,
                &[("plate_h".to_string(), Quantity::mm(7.0))].into(),
                &Scope::Assembly,
                "nested",
            )
            .expect("set script"),
            "set",
        ),
    ] {
        let members = ts
            .lines()
            .find(|l| l.starts_with("const MEMBERS"))
            .unwrap_or_else(|| panic!("{what}: no MEMBERS"));
        for (name, path) in [
            ("br/a", "[0, 1]"),
            ("br/b", "[0, 2]"),
            ("cover", "[3]"),
            ("s1", "[4]"),
            ("s2", "[5]"),
        ] {
            assert!(
                members.contains(&format!("['{name}', {path}]")),
                "{what}: {members}"
            );
        }
        assert!(
            ts.contains("function tagOf("),
            "{what}: the prelude's lookup"
        );
        assert!(!ts.contains(".occurrences.item(path[0])"), "{what}");
    }
    // Every id is the tag of the occurrence of that name, set where the script places it.
    let ts = emit(&model, "nested", Scope::Assembly);
    let lines: Vec<&str> = ts.lines().collect();
    for (k, name) in ["br", "a", "b", "cover", "s1", "s2"].iter().enumerate() {
        let at = lines
            .iter()
            .position(|l| l.trim_start().starts_with(&format!("const o{k} = ")))
            .unwrap_or_else(|| panic!("o{k} is placed"));
        assert_eq!(lines[at - 1].trim(), format!("// occurrence {name}"));
        assert_eq!(lines[at + 1].trim(), format!("tag(o{k}, {k});"));
    }
}

#[test]
fn a_construct_fusion_cannot_build_is_reported_never_dropped() {
    let mut b = ModelBuilder::new("odd");
    b.param("w", Quantity::mm(10.0)).unwrap();
    let c = b.component("odd", ComponentRole::Made);
    let body = b.body(c, "odd");
    let gear = b.body(c, "gear");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("w").unwrap(),
        z: b.e("w").unwrap(),
    };
    b.feature(c, "box", FeatureKind::Primitive { shape, body });
    let normal = b.v3("1", "1", "0").unwrap();
    b.feature(c, "diagonal mirror", FeatureKind::Mirror { body, normal });
    b.feature(
        c,
        "gear",
        FeatureKind::Frozen(Frozen {
            body: gear,
            geometry: FrozenRef {
                id: "shape#7".to_string(),
                brep: None,
            },
            ignores: vec!["w".to_string()],
            reason: String::new(),
        }),
    );
    let id = b.identity().unwrap();
    b.occurrence(None, "odd", c, id);
    let m = b.finish().unwrap();
    match FusionTarget.emit(&m, &EmitOptions::default()) {
        Err(EmitError::Unsupported(u)) => {
            let sites: Vec<(&str, Construct)> =
                u.iter().map(|x| (x.site.as_str(), x.construct)).collect();
            assert_eq!(
                sites,
                vec![
                    ("odd/diagonal mirror", Construct::Mirror),
                    ("odd/gear", Construct::Frozen)
                ]
            );
        }
        other => panic!("expected the unsupported constructs, got {other:?}"),
    }
}

#[test]
fn structural_parameters_are_built_in_and_fixed_numbers_are_stated() {
    let mut b = ModelBuilder::new("row");
    b.param("n", Quantity::count(4.0)).unwrap();
    b.param("pitch", Quantity::mm(10.0)).unwrap();
    b.structural("n").unwrap();
    let c = b.component("row", ComponentRole::Made);
    let body = b.body(c, "peg");
    let shape = Primitive::Cylinder {
        diameter: b.e("pitch / 2").unwrap(),
        height: b.e("5mm").unwrap(),
    };
    b.feature(c, "peg", FeatureKind::Primitive { shape, body });
    let layout = PatternLayout::Linear {
        direction: Axis::X,
        count: b.e("n").unwrap(),
        spacing: b.e("pitch * n / 4").unwrap(),
    };
    b.feature(
        c,
        "row",
        FeatureKind::Pattern {
            of: PatternOf::Bodies(body),
            layout,
        },
    );
    b.fixed("row/peg:height", &["pitch"], "computed by hypot");
    let id = b.identity().unwrap();
    b.occurrence(None, "row", c, id);
    let m = b.finish().unwrap();
    let ts = emit(&m, "row", Scope::Assembly);
    // `n` is no user parameter; its uses are its value at export.
    assert!(!ts.contains("param('n'"), "{ts}");
    assert!(
        ts.contains("linPattern(root, b0_0, 0, '4', '{pitch} * 4 / 4');"),
        "{ts}"
    );
    assert!(ts.contains("parameter n = 4 is STRUCTURAL"), "{ts}");
    assert!(
        ts.contains("row/peg:height: held at its value at export although it depends on pitch"),
        "{ts}"
    );
    let values = [("n".to_string(), Quantity::count(5.0))]
        .into_iter()
        .collect();
    assert!(matches!(
        set_parameters_script(&m, &values, &Scope::Assembly, "pegboard"),
        Err(EmitError::Options(_))
    ));
}

#[test]
fn frozen_bodies_share_one_runtime_and_get_distinct_names() {
    let mut b = ModelBuilder::new("two");
    let frozen = |b: &mut ModelBuilder, comp: &str, lo: [f64; 3]| {
        let c = b.component(comp, ComponentRole::Made);
        let body = b.body(c, "block");
        b.feature(
            c,
            "block",
            FeatureKind::Frozen(Frozen {
                body,
                geometry: FrozenRef {
                    id: comp.to_string(),
                    brep: Some(Box::new(models::box_desc(lo, [lo[0] + 1.0, 2.0, 3.0]))),
                },
                ignores: vec![],
                reason: String::new(),
            }),
        );
        c
    };
    let a = frozen(&mut b, "a", [0.0, 0.0, 0.0]);
    let c = frozen(&mut b, "c", [5.0, 0.0, 0.0]);
    let id = b.identity().unwrap();
    b.occurrence(None, "a", a, id);
    b.occurrence(None, "c", c, id);
    let m = b.finish().unwrap();
    let ts = emit(&m, "two", Scope::Assembly);
    assert_eq!(ts.matches("function datumFrozenBody(").count(), 1, "{ts}");
    assert!(
        ts.contains("function datumFrozen_block(") && ts.contains("function datumFrozen_block_2(")
    );
    assert!(
        ts.contains("b0_0 = [datumFrozen_block(c0)];")
            && ts.contains("b1_0 = [datumFrozen_block_2(c1)];")
    );
}

#[test]
fn the_capability_table_covers_every_construct() {
    let caps = FusionTarget.capabilities();
    assert_eq!(caps.target, "fusion");
    let listed: Vec<Construct> = caps.rows.iter().map(|r| r.construct).collect();
    assert_eq!(listed, Construct::ALL.to_vec());
}

/// The GUARDS row of a script (the line after `const GUARDS`).
fn guards_line(ts: &str) -> &str {
    ts.lines()
        .find(|l| l.trim_start().starts_with("const GUARDS"))
        .unwrap_or_else(|| panic!("no GUARDS: {ts}"))
}

// Value: protects=a guard over a DERIVED parameter names that live Fusion parameter (the one
// the geometry follows), so a direct edit of it in Fusion is checked; a comparison with a
// Count on EITHER side is decided in datum's absolute band (`quantity_approx_eq`), not a
// relative one; fails_when=the guard inlines the derived formula again or the floor reads
// only the left side; why_new=review findings writer.rs:1830 / writer.rs:1837; seam=the
// writer's guard table; no_claim=Fusion evaluates it (the acceptance)
#[test]
fn guards_name_live_derived_parameters_and_counts_compare_absolutely() {
    let mut b = ModelBuilder::new("g");
    b.param("w", Quantity::mm(40.0)).unwrap();
    b.derived("dd", "w * 2 + 3mm").unwrap();
    b.param("n", Quantity::count(4.0)).unwrap();
    b.param("k", Quantity::ratio(4.0)).unwrap();
    b.guard("dd", CmpOp::Lt, "100mm").unwrap();
    b.guard("k", CmpOp::Eq, "n").unwrap();
    let c = b.component("g", ComponentRole::Made);
    let body = b.body(c, "g");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("dd").unwrap(),
        z: b.e("k * 1mm").unwrap(),
    };
    b.feature(c, "box", FeatureKind::Primitive { shape, body });
    let id = b.identity().unwrap();
    b.occurrence(None, "g", c, id);
    let m = b.finish().unwrap();
    let ts = emit(&m, "g", Scope::Assembly);
    let row = guards_line(&ts);
    assert!(
        row.contains("['{dd}', '<', '100 mm', 'mm', 0.1, 1, true, 'dd < 100mm']"),
        "{row}"
    );
    assert!(
        !row.contains("{w} * 2"),
        "the formula is not inlined: {row}"
    );
    assert!(
        row.contains("['{k}', '==', '{n}', '', 1, -1, true, 'k == n']"),
        "{row}"
    );
}

// Value: protects=the parameters script decides the conditions on ALL its new values
// together (every parameter of the export substituted by its new value / live expression,
// resolved through each other) and, when the recompute's health or conditions fail, puts
// EVERY parameter back, recomputes, then fails; a tie within datum's band keeps the
// outcome recorded at export; name maps have no prototype (a parameter named `constructor`);
// fails_when=the preflight evaluates against the old values, a post-check failure leaves the
// new values assigned, or `constructor` resolves to Object's; why_new=review findings
// writer.rs:2268 / prelude.rs:76 / prelude.rs:72; seam=the generated text (the logic was run
// under bun against a mocked unitsManager in review); no_claim=real Fusion
#[test]
fn the_parameters_script_decides_together_restores_on_failure_and_has_no_prototype_names() {
    let mut b = ModelBuilder::new("c");
    b.param("constructor", Quantity::mm(10.0)).unwrap();
    b.param("w", Quantity::mm(20.0)).unwrap();
    b.guard("constructor", CmpOp::Le, "w").unwrap();
    let c = b.component("c", ComponentRole::Made);
    let body = b.body(c, "c");
    let shape = Primitive::Box {
        x: b.e("w").unwrap(),
        y: b.e("constructor").unwrap(),
        z: b.e("w").unwrap(),
    };
    b.feature(c, "box", FeatureKind::Primitive { shape, body });
    let id = b.identity().unwrap();
    b.occurrence(None, "c", c, id);
    let m = b.finish().unwrap();
    let ts = emit(&m, "c", Scope::Assembly);
    assert!(
        ts.contains("param('constructor', 'constructor', '10 mm', 'mm'"),
        "{ts}"
    );
    let set = set_parameters_script(
        &m,
        &[("w".to_string(), Quantity::mm(30.0))].into(),
        &Scope::Assembly,
        "c",
    )
    .expect("set script");
    for script in [&ts, &set] {
        assert!(
            script.contains("const NAMES: { [datum: string]: string } = Object.create(null);"),
            "{script}"
        );
        assert!(script.contains("if (!has(NAMES, datum)) throw"), "{script}");
        assert!(
            script.contains("Object.prototype.hasOwnProperty.call(m, k)"),
            "{script}"
        );
        // A tie keeps the recorded outcome; only a clear difference flips.
        assert!(
            script.contains("const holds = op === '==' || op === '===' ? tie : tie ? outcome"),
            "{script}"
        );
    }
    let at = |needle: &str| {
        set.find(needle)
            .unwrap_or_else(|| panic!("`{needle}` in {set}"))
    };
    // Every parameter's expression, the new values over them, resolved through each other.
    let old = at(
        "for (const d of Object.keys(NAMES)) OLD[NAMES[d]] = ups.itemByName(NAMES[d])!.expression;",
    );
    let merged = at("for (const n of Object.keys(OLD)) AT[n] = has(NEW, n) ? NEW[n] : OLD[n];");
    let pre = at("checkGuards(GUARDS, AT, 'the new values (nothing was changed)');");
    assert!(set.contains("subst(E(l), sub)"), "{set}");
    // Assigned, recomputed and checked inside the rollback.
    let try_ =
        at("  try {\n    for (const [d] of SET) ups.itemByName(N(d))!.expression = NEW[N(d)];");
    let post = at("    checkGuards(GUARDS, {}, 'after the recompute');\n  } catch (err) {");
    let restore = at("if (p.expression !== OLD[n]) p.expression = OLD[n];");
    let recompute = at("try { DESIGN.computeAll(); } catch (e3)");
    let fail = at("throw new Error(String(err) +");
    assert!(
        old < merged
            && merged < pre
            && pre < try_
            && try_ < post
            && post < restore
            && restore < recompute
            && recompute < fail,
        "{set}"
    );
}

// Value: protects=a split export's main script refuses data scripts of another export: every
// data script stores its mark (the export identity, its index and the count) and the main
// script checks each one BEFORE it stamps the design or builds; the identity names the
// export's scope (a `--part` component by its unsanitized name); fails_when=the chunks are
// read by body name alone or two scopes share an identity; why_new=review findings
// writer.rs:2003 / writer.rs:1887; seam=emit_calls; no_claim=Fusion's attribute API
#[test]
fn a_split_export_checks_its_own_data_scripts_and_identities_name_the_scope() {
    use datum_param::targets::fusion::{emit_calls_with, export_identity};
    let m = models::frozen_join();
    let options = EmitOptions {
        stem: "fj".to_string(),
        scope: Scope::Assembly,
        report: true,
        parameters: None,
    };
    let files = emit_calls_with(&m, &options, 2000, None, false).expect("split");
    assert!(
        files.len() >= 2,
        "{:?}",
        files.iter().map(|f| &f.path).collect::<Vec<_>>()
    );
    let (main, data) = files.split_last().unwrap();
    let id = export_identity(&m, "fj", &Scope::Assembly);
    assert!(id.starts_with("fj (assembly) "), "{id}");
    let n = data.len();
    for (k, f) in data.iter().enumerate() {
        let mark = format!(
            "design.attributes.add('datum_data', \"part {}\", \"{id} {}/{n}\");",
            k + 1,
            k + 1
        );
        assert!(f.contents.contains(&mark), "{}: {}", f.path, f.contents);
    }
    let ts = &main.contents;
    let check = ts
        .find(&format!("checkData('{id}', {n});"))
        .unwrap_or_else(|| panic!("{ts}"));
    let stamp = ts
        .find("DESIGN.attributes.add('datum', 'export', ")
        .expect("the stamp");
    let first_param = ts.find("param('plate_t'").expect("a parameter");
    assert!(check < stamp && stamp < first_param, "{ts}");
    assert!(ts.contains("function checkData("), "{ts}");
    // Another scope is another identity.
    let pegboard = models::pegboard();
    assert_ne!(
        export_identity(&pegboard, "p", &Scope::Assembly),
        export_identity(&pegboard, "p", &Scope::Component(ComponentId(1)))
    );
    assert_ne!(
        export_identity(&pegboard, "p", &Scope::Component(ComponentId(0))),
        export_identity(&pegboard, "p", &Scope::Component(ComponentId(1)))
    );
}
