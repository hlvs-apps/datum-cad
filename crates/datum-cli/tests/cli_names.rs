//! CLI tests for PART NAMES (LANGUAGE.md §7.5): `part.name = "…";`, the project file
//! `datum.toml`, the name registry and `datum names`; where the names appear (the per-part
//! export's files, the assembled STEP's products, `datum assembly`, `datum bom`) and the
//! writing commands' refusal of an unregistered name (`E0209`). Requires the default `occt`
//! feature (the export and the assembled STEP build geometry).

use std::path::{Path, PathBuf};
use std::process::Command;

/// A process-unique scratch directory (pid + counter), created empty.
fn scratch(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let d = std::env::temp_dir().join(format!("datum_cli_names_{stem}_{}_{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("scratch dir");
    d
}

/// Run `datum <args...>` in `dir`: (exit code, stdout, stderr without ANSI styling).
fn run(dir: &Path, args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let strip = |b: &[u8]| {
        let s = String::from_utf8_lossy(b).into_owned();
        let mut out = String::new();
        let mut it = s.chars().peekable();
        while let Some(c) = it.next() {
            if c == '\u{1b}' {
                for d in it.by_ref() {
                    if d.is_ascii_alphabetic() {
                        break;
                    }
                }
            } else {
                out.push(c);
            }
        }
        out
    };
    (out.status.code(), strip(&out.stdout), strip(&out.stderr))
}

const PROJECT: &str = r#"[project]
name = "Testprojekt"

[naming]
pattern = "{rang}-{gruppe}-{verfahren}-{person}{nummer}_{beschreibung}"
key = ["person", "nummer"]

[field.rang]
title = "Rang"
choices = [
  { code = "1", meaning = "Subsystem", kind = "assembly" },
  { code = "3", meaning = "Einzelteil", kind = "part" },
]

[field.gruppe]
title = "Gruppe"
choices = ["EX", "BS"]

[field.verfahren]
title = "Fertigungsverfahren"
choices = [
  { code = "A", meaning = "Additiv", processes = ["fdm", "sla"] },
  { code = "D", meaning = "Divers" },
]

[field.person]
title = "Person"
choices = ["1", "2"]

[field.nummer]
title = "Laufnummer"
digits = 3

[field.beschreibung]
title = "Beschreibung"
text = true
"#;

/// The glued example with names: a tray, two copies of one disc builder (named inside it),
/// a cover and the assembly.
fn named_design() -> String {
    let src = std::fs::read_to_string(format!(
        "{}/../../examples/glued_assembly.datum",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("read the example");
    src.replace(
        "    return assembly(base, disc, board, cover, pad);",
        "    base.name = \"3-BS-A-2001_Schale\";\n    cover.name = \"3-BS-A-2002_Deckel\";\n    \
         let g = assembly(base, disc, board, cover, pad);\n    g.name = \"1-BS-D-2000_Kiste\";\n    \
         return g;",
    )
}

fn project_with(design: &str) -> PathBuf {
    let d = scratch("proj");
    std::fs::write(d.join("datum.toml"), PROJECT).unwrap();
    std::fs::write(d.join("main.datum"), design).unwrap();
    d
}

#[test]
fn register_then_export_names_the_files_and_the_step_products() {
    let d = project_with(&named_design());
    // Unregistered: check warns (exit 0) …
    let (code, out, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(0), "{out}{err}");
    assert_eq!(err.matches("[W0200]").count(), 3, "{err}");
    assert!(
        out.contains("glued_assembly «1-BS-D-2000_Kiste» [fdm]"),
        "{out}"
    );
    // … every writing command refuses (E0209), nothing written.
    let (code, _, err) = run(&d, &["export", "main.datum", "-o", "out"]);
    assert_eq!(code, Some(1), "{err}");
    assert!(err.contains("[E0209]"), "{err}");
    assert!(!d.join("out").exists());
    let (code, _, err) = run(&d, &["assembly", "main.datum", "-o", "a.step"]);
    assert_eq!(code, Some(1), "{err}");
    assert!(
        err.contains("[E0209]") && !d.join("a.step").exists(),
        "{err}"
    );

    // Register: the registry lists each name with its naming site, sorted.
    let (code, out, err) = run(&d, &["names", "register", "main.datum"]);
    assert_eq!(code, Some(0), "{out}{err}");
    let reg = std::fs::read_to_string(d.join("datum-names.toml")).unwrap();
    let names: Vec<&str> = reg.lines().filter(|l| l.starts_with("name = ")).collect();
    assert_eq!(
        names,
        [
            "name = \"1-BS-D-2000_Kiste\"",
            "name = \"3-BS-A-2001_Schale\"",
            "name = \"3-BS-A-2002_Deckel\""
        ]
    );
    assert!(
        reg.contains("part = \"main.datum:glued_assembly:base\""),
        "{reg}"
    );
    // A second register finds nothing new and leaves the file byte-identical.
    let (code, out, _) = run(&d, &["names", "register", "main.datum"]);
    assert_eq!(code, Some(0));
    assert!(out.contains("nothing to register"), "{out}");
    assert_eq!(
        std::fs::read_to_string(d.join("datum-names.toml")).unwrap(),
        reg
    );
    let (code, _, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(0));
    assert!(!err.contains("W0200"), "{err}");

    // The per-part export: a named part's files are its name, the member beside it.
    let (code, out, err) = run(&d, &["export", "main.datum", "-o", "out"]);
    assert_eq!(code, Some(0), "{out}{err}");
    for f in [
        "3-BS-A-2001_Schale.step",
        "3-BS-A-2002_Deckel.stl",
        "disc.step",
        "pad.stl",
    ] {
        assert!(d.join("out").join(f).is_file(), "{f}: {out}");
    }
    assert!(
        out.contains("part `3-BS-A-2001_Schale` (member `base`)"),
        "{out}"
    );
    let step = std::fs::read_to_string(d.join("out/3-BS-A-2002_Deckel.step")).unwrap();
    assert!(
        step.contains("'3-BS-A-2002_Deckel'"),
        "the part's STEP product is its name"
    );

    // The assembled STEP: a named member's product is its name, its instance the member.
    let (code, out, err) = run(&d, &["assembly", "main.datum", "-o", "a.step"]);
    assert_eq!(code, Some(0), "{out}{err}");
    assert!(out.contains("part #0 `base` «3-BS-A-2001_Schale»"), "{out}");
    let step = std::fs::read_to_string(d.join("a.step")).unwrap();
    assert!(
        step.contains("PRODUCT('3-BS-A-2001_Schale'"),
        "product named by the part name"
    );
    assert!(
        step.contains("PRODUCT('1-BS-D-2000_Kiste'"),
        "top product named by the assembly"
    );
    assert!(
        step.contains("'base'"),
        "the instance keeps the member name"
    );
    assert!(
        step.contains("PRODUCT('disc'"),
        "an unnamed member is unchanged"
    );

    // The BOM's named parts list.
    let (code, out, _) = run(&d, &["bom", "main.datum"]);
    assert_eq!(code, Some(0));
    assert!(out.contains("named parts:"), "{out}");
    assert!(
        out.lines()
            .any(|l| l.contains("1  3-BS-A-2001_Schale") && l.contains("base")),
        "{out}"
    );
    assert!(
        out.lines()
            .any(|l| l.contains("1-BS-D-2000_Kiste") && l.contains("assembly")),
        "{out}"
    );
}

#[test]
fn rename_retire_and_rebind_keep_every_name() {
    let d = project_with(&named_design());
    assert_eq!(run(&d, &["names", "register", "main.datum"]).0, Some(0));

    // Rename (same number, new description): the old name stays retired → the new one.
    let (code, out, err) = run(
        &d,
        &[
            "names",
            "rename",
            ".",
            "3-BS-A-2002_Deckel",
            "3-BS-A-2002_Lid",
        ],
    );
    assert_eq!(code, Some(0), "{out}{err}");
    let reg = std::fs::read_to_string(d.join("datum-names.toml")).unwrap();
    assert!(reg.contains("name = \"3-BS-A-2002_Deckel\"\npart = \"main.datum:glued_assembly:cover\"\nstatus = \"retired\"\nrenamed_to = \"3-BS-A-2002_Lid\""), "{reg}");
    // The source still says the old name: E0208 (renamed), until it is changed.
    let (code, _, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(1));
    assert!(
        err.contains("[E0208]") && err.contains("renamed to `3-BS-A-2002_Lid`"),
        "{err}"
    );
    let src = std::fs::read_to_string(d.join("main.datum")).unwrap();
    std::fs::write(
        d.join("main.datum"),
        src.replace("3-BS-A-2002_Deckel", "3-BS-A-2002_Lid"),
    )
    .unwrap();
    assert_eq!(run(&d, &["check", "main.datum"]).0, Some(0));

    // A rename onto another part's number, or breaking the convention, is refused.
    let (code, _, err) = run(
        &d,
        &["names", "rename", ".", "3-BS-A-2002_Lid", "3-BS-A-2001_Lid"],
    );
    assert_eq!(code, Some(2));
    assert!(
        err.contains("[E0210]") && err.contains("belongs to `3-BS-A-2001_Schale`"),
        "{err}"
    );
    let (code, _, err) = run(
        &d,
        &["names", "rename", ".", "3-BS-A-2002_Lid", "3-BS-Q-2002_Lid"],
    );
    assert_eq!(code, Some(2));
    assert!(err.contains("Fertigungsverfahren"), "{err}");

    // A second rename of the same number (a chain) is fine.
    let (code, _, err) = run(
        &d,
        &[
            "names",
            "rename",
            ".",
            "3-BS-A-2002_Lid",
            "3-BS-A-2002_Lid2",
        ],
    );
    assert_eq!(code, Some(0), "{err}");
    let (code, _, err) = run(
        &d,
        &[
            "names",
            "rename",
            ".",
            "3-BS-A-2002_Lid2",
            "3-BS-A-2002_Lid",
        ],
    );
    assert_eq!(code, Some(2), "a retired name is never given again: {err}");
    let src = std::fs::read_to_string(d.join("main.datum")).unwrap();
    std::fs::write(
        d.join("main.datum"),
        src.replace("3-BS-A-2002_Lid", "3-BS-A-2002_Lid2"),
    )
    .unwrap();
    assert_eq!(run(&d, &["check", "main.datum"]).0, Some(0));

    // Retire: the number is never given again — not even to a new description.
    let (code, _, _) = run(
        &d,
        &[
            "names",
            "retire",
            ".",
            "3-BS-A-2002_Lid2",
            "--note",
            "zu dünn",
        ],
    );
    assert_eq!(code, Some(0));
    let src = std::fs::read_to_string(d.join("main.datum")).unwrap();
    std::fs::write(
        d.join("main.datum"),
        src.replace("3-BS-A-2002_Lid2", "3-BS-A-2002_Deckel2"),
    )
    .unwrap();
    let (code, _, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(1));
    assert!(
        err.contains("[E0208]") && err.contains("was retired"),
        "{err}"
    );

    // Rebind: the `.name` assignment moved (another binding): E0208 until rebound.
    let src = std::fs::read_to_string(d.join("main.datum")).unwrap();
    let src = src
        .replace("3-BS-A-2002_Deckel2", "3-BS-A-2003_Deckel")
        .replace(
            "    base.name = \"3-BS-A-2001_Schale\";\n",
            "    let schale = base;\n    schale.name = \"3-BS-A-2001_Schale\";\n",
        );
    std::fs::write(d.join("main.datum"), src).unwrap();
    let (code, _, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(1));
    assert!(
        err.contains("[E0208]") && err.contains("datum names rebind"),
        "{err}"
    );
    let (code, out, err) = run(&d, &["names", "rebind", "main.datum", "3-BS-A-2001_Schale"]);
    assert_eq!(code, Some(0), "{out}{err}");
    assert!(
        out.contains("main.datum:glued_assembly:base` → `main.datum:glued_assembly:schale"),
        "{out}"
    );
    assert_eq!(run(&d, &["names", "register", "main.datum"]).0, Some(0));
    let (code, out, err) = run(&d, &["names", "list", "main.datum"]);
    assert_eq!(code, Some(0), "{err}");
    assert!(
        out.contains("3-BS-A-2003_Deckel  part ×1  main.datum:glued_assembly:cover  [registered]"),
        "{out}"
    );
    // Nothing is ever deleted: 6 entries (3 first, the two renames' new ones, the new deckel).
    let reg = std::fs::read_to_string(d.join("datum-names.toml")).unwrap();
    assert_eq!(reg.matches("[[name]]").count(), 6, "{reg}");
}

#[test]
fn names_refuses_without_a_project_and_unknown_names() {
    let d = scratch("noproj");
    std::fs::write(
        d.join("main.datum"),
        "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); a.name = \"a\"; emit a; }\n",
    )
    .unwrap();
    // Without a project file a plain name is fine, and nothing is registered.
    let (code, out, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(0), "{err}");
    assert!(out.contains("OK: a «a» [fdm]"), "{out}");
    let (code, _, err) = run(&d, &["names", "register", "main.datum"]);
    assert_eq!(code, Some(2));
    assert!(
        err.contains("[E0210]") && err.contains("no project file"),
        "{err}"
    );
    // An export writes `a.step` / `a.stl` (no registry, no refusal).
    let (code, _, err) = run(&d, &["export", "main.datum", "-o", "out"]);
    assert_eq!(code, Some(0), "{err}");
    assert!(d.join("out/a.step").is_file());

    let p = project_with("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }\n");
    let (code, _, err) = run(&p, &["names", "retire", ".", "3-BS-A-2001_X"]);
    assert_eq!(code, Some(2));
    assert!(err.contains("not in the registry"), "{err}");
}

#[test]
fn a_named_mechanism_part_is_one_file_with_its_copy_count() {
    // Copies named inside their builder (every call names its copy) are one file.
    let d = scratch("copies");
    std::fs::write(
        d.join("main.datum"),
        "fn platte() -> Solid { let t = box(10mm, 10mm, 2mm); t.name = \"platte\"; return t; }\n\
         fn main() { process fdm; let a = platte(); let b = platte(); emit assembly(a, b); }\n",
    )
    .unwrap();
    let (code, out, err) = run(&d, &["export", "main.datum", "-o", "out"]);
    assert_eq!(code, Some(0), "{out}{err}");
    assert!(out.contains("part `platte` (member `a`) × 2"), "{out}");
    let mut files: Vec<String> = std::fs::read_dir(d.join("out"))
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    files.sort();
    // One print file for both copies, and the deliverable's 3MF of its printed parts.
    assert_eq!(files, ["assembly.3mf", "platte.step", "platte.stl"]);
}

/// The folder TREE (`[tree]` of datum.toml, docs/targets/FUSION.md §15): the documents export
/// writes each document's folder into its manifest and the tree line into the main script; a
/// document the rules place nowhere is `W0950` (the export is still written).
#[test]
fn the_documents_export_places_every_document_by_the_tree_rules() {
    let d = project_with(&named_design());
    let tree = "\n[tree]\nsubsystem = \"{beschreibung}\"\nretired = \"Verworfen\"\n\
                helpers = \"Subsysteme/{subsystem}\"\n\
                [[tree.rule]]\nwhen = { rang = \"3\" }\npath = \"Komponenten/{subsystem}\"\n\
                [[tree.rule]]\nwhen = { rang = \"1\" }\npath = \"Subsysteme/{subsystem}\"\n";
    std::fs::write(d.join("datum.toml"), format!("{PROJECT}{tree}")).unwrap();
    let (code, out, err) = run(&d, &["names", "register", "main.datum"]);
    assert_eq!(code, Some(0), "{out}{err}");
    let export = |out_dir: &str| {
        run(
            &d,
            &[
                "export",
                "main.datum",
                "--target",
                "fusion",
                "--documents",
                "-o",
                out_dir,
            ],
        )
    };
    let (code, out, err) = export("t1");
    assert_eq!(code, Some(0), "{out}{err}");
    // The unnamed parts (the disc, the board, the pad, the bought screws) have no folder.
    assert!(err.contains("[W0950]"), "{err}");
    assert!(err.contains("`disc`: an unnamed part"), "{err}");
    let main = std::fs::read_to_string(d.join("t1/1-BS-D-2000_Kiste.fusion.ts")).unwrap();
    assert!(
        main.contains("\"folder\":\"Subsysteme/Kiste\""),
        "the assembly by its Rang: {main}"
    );
    assert!(
        main.contains(
            "// DATUM-TREE {\"scope\":\"name:main.datum:glued_assembly:g\",\"subsystem\":\"Kiste\",\
             \"retired\":\"Verworfen\",\"collapse\":true,\"discarded\":[]}"
        ),
        "{main}"
    );
    let part = std::fs::read_to_string(d.join("t1/1-BS-D-2000_Kiste.3-BS-A-2001_Schale.fusion.ts"))
        .unwrap();
    assert!(
        part.contains("\"folder\":\"Komponenten/Kiste\""),
        "{}",
        part.lines().nth(1).unwrap_or("")
    );
    // A fallback for unnamed parts: every document placed, no warning.
    std::fs::write(
        d.join("datum.toml"),
        format!(
            "{PROJECT}{}",
            tree.replace(
                "[tree]\n",
                "[tree]\nunnamed = \"Komponenten/{subsystem}/Kaufteile\"\n"
            )
        ),
    )
    .unwrap();
    let (code, out, err) = export("t2");
    assert_eq!(code, Some(0), "{out}{err}");
    assert!(!err.contains("W0950"), "{err}");
    // A broken rule is E0950 with a caret into datum.toml.
    std::fs::write(
        d.join("datum.toml"),
        format!("{PROJECT}\n[[tree.rule]]\nwhen = {{ stufe = \"3\" }}\npath = \"K\"\n"),
    )
    .unwrap();
    let (code, _, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(1), "{err}");
    assert!(
        err.contains("[E0950]") && err.contains("no field `stufe`"),
        "{err}"
    );
    assert!(
        err.contains("datum.toml"),
        "the caret in the project file: {err}"
    );
}

/// `datum <args...>` in `dir` with a fixed clock (`SOURCE_DATE_EPOCH` = 2026-12-04).
fn run_dated(dir: &Path, args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", "off")
        .env("SOURCE_DATE_EPOCH", "1796385600")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

const PARTLIST: &str = r#"
[partlist]
columns = [
  { title = "Nr", value = "{number}" },
  { title = "Rang", value = "{rang}" },
  { title = "Status", value = "{status}" },
  { title = "Beschreibung", value = "{beschreibung}" },
  { title = "Dateiname", value = "{name}" },
  { title = "Rev" },
  { title = "Datum", value = "{date}" },
  { title = "Bemerkung", value = "{note}" },
]
status = { active = "A", retired = "V" }
date_format = "dd.mm.yyyy"
"#;

#[test]
fn the_part_list_is_never_written_over_its_sources() {
    let d = project_with(&named_design());
    let (code, out, err) = run(&d, &["names", "register", "main.datum"]);
    assert_eq!(code, Some(0), "{out}{err}");
    std::fs::create_dir_all(d.join("sub")).unwrap();
    let sources = ["datum-names.toml", "datum.toml", "main.datum"];
    let before: Vec<Vec<u8>> = sources
        .iter()
        .map(|f| std::fs::read(d.join(f)).unwrap())
        .collect();
    // The registry, the project file and the design — also through `..`.
    for (input, target) in [
        (".", "datum-names.toml"),
        (".", "sub/../datum-names.toml"),
        (".", "./datum.toml"),
        ("main.datum", "main.datum"),
        ("main.datum", "sub/../main.datum"),
    ] {
        let (code, _, err) = run(&d, &["names", "csv", input, "-o", target]);
        assert_eq!(code, Some(2), "-o {target}: {err}");
        assert!(
            err.contains("[E0210]") && err.contains("the part list is never written over it"),
            "-o {target}: {err}"
        );
    }
    // A link to the registry.
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(d.join("datum-names.toml"), d.join("liste.csv")).unwrap();
        let (code, _, err) = run(&d, &["names", "csv", ".", "-o", "liste.csv"]);
        assert_eq!(code, Some(2), "{err}");
        assert!(err.contains("is the name registry"), "{err}");
        std::fs::remove_file(d.join("liste.csv")).unwrap();
    }
    for (f, b) in sources.iter().zip(&before) {
        assert_eq!(&std::fs::read(d.join(f)).unwrap(), b, "{f} unchanged");
    }
    // Any other file is written.
    let (code, _, err) = run(&d, &["names", "csv", ".", "-o", "sub/liste.csv"]);
    assert_eq!(code, Some(0), "{err}");
    assert!(d.join("sub/liste.csv").is_file());
}

#[test]
fn the_part_list_csv_and_the_registry_dates() {
    let d = project_with(&named_design());
    std::fs::write(d.join("datum.toml"), format!("{PROJECT}{PARTLIST}")).unwrap();
    // register / retire stamp today's date (the fixed clock).
    let (code, out, err) = run_dated(&d, &["names", "register", "main.datum"]);
    assert_eq!(code, Some(0), "{out}{err}");
    let (code, _, err) = run_dated(
        &d,
        &[
            "names",
            "retire",
            ".",
            "3-BS-A-2002_Deckel",
            "--note",
            "weg; alt",
        ],
    );
    assert_eq!(code, Some(0), "{err}");
    let reg = std::fs::read_to_string(d.join("datum-names.toml")).unwrap();
    assert!(
        reg.contains("status = \"retired\"\nnote = \"weg; alt\"\nregistered_on = \"2026-12-04\"\nretired_on = \"2026-12-04\"\n"),
        "{reg}"
    );
    assert_eq!(reg.matches("registered_on = \"2026-12-04\"").count(), 3);

    // The CSV: BOM, `;`, CRLF, sorted by number, active only.
    let (code, _, err) = run(&d, &["names", "csv", ".", "-o", "liste.csv"]);
    assert_eq!(code, Some(0), "{err}");
    let csv = std::fs::read(d.join("liste.csv")).unwrap();
    assert_eq!(
        String::from_utf8(csv).unwrap(),
        "\u{feff}Nr;Rang;Status;Beschreibung;Dateiname;Rev;Datum;Bemerkung\r\n\
         2000;1;A;Kiste;1-BS-D-2000_Kiste;;04.12.2026;\r\n\
         2001;3;A;Schale;3-BS-A-2001_Schale;;04.12.2026;\r\n"
    );
    // With the retired names; stdout is the same bytes; a field with `;` is quoted.
    let (code, out, _) = run(&d, &["names", "csv", ".", "--include-retired"]);
    assert_eq!(code, Some(0));
    assert!(
        out.ends_with("2002;3;V;Deckel;3-BS-A-2002_Deckel;;04.12.2026;\"weg; alt\"\r\n"),
        "{out:?}"
    );

    // Backfill: a known date for an entry without one, never over an existing one.
    let reg = reg.replace("registered_on = \"2026-12-04\"\n", "");
    std::fs::write(d.join("datum-names.toml"), &reg).unwrap();
    let (_, _, err) = run(&d, &["names", "csv", ".", "-o", "liste.csv"]);
    assert_eq!(err.matches("[W0966]").count(), 2, "{err}");
    let (code, out, err) = run(
        &d,
        &[
            "names",
            "backfill",
            ".",
            "--registered",
            "2026-12-03",
            "--retired",
            "2026-12-05",
            "3-BS-A-2002_Deckel",
        ],
    );
    assert_eq!(code, Some(0), "{out}{err}");
    assert!(
        out.contains("registered_on = 2026-12-03") && !out.contains("retired_on"),
        "{out}"
    );
    let reg = std::fs::read_to_string(d.join("datum-names.toml")).unwrap();
    assert!(
        reg.contains("registered_on = \"2026-12-03\"\nretired_on = \"2026-12-04\""),
        "{reg}"
    );
    // Refusals: a bad date, no flag, an unknown name.
    for args in [
        &["names", "backfill", ".", "--registered", "3.12.2026"][..],
        &["names", "backfill", "."][..],
        &[
            "names",
            "backfill",
            ".",
            "--registered",
            "2026-12-03",
            "nix",
        ][..],
    ] {
        let (code, _, err) = run(&d, args);
        assert_eq!(code, Some(2), "{args:?}: {err}");
        assert!(err.contains("[E0210]"), "{err}");
    }
    // A broken [partlist] is E0965 with a caret into datum.toml, for every compile.
    std::fs::write(
        d.join("datum.toml"),
        format!("{PROJECT}\n[partlist]\ncolumns = [{{ title = \"X\", value = \"{{stufe}}\" }}]\n"),
    )
    .unwrap();
    let (code, _, err) = run(&d, &["check", "main.datum"]);
    assert_eq!(code, Some(1), "{err}");
    assert!(
        err.contains("[E0965]") && err.contains("`{stufe}`"),
        "{err}"
    );
}

#[test]
fn registered_printed_coils_share_one_relaxed_export_across_assembly_views() {
    let source = include_str!("../../../examples/printed_coil_spring.datum")
        .replace("fn main() {\n    process fdm;", "fn rig(gap: Length) -> Part {")
        .replace("30mm, 12mm), 29mm", "30mm, gap), 29mm")
        .replace("31mm, 15mm, 15mm);", "31mm, 15mm, 3mm + gap);")
        .replace(
            "    let bias = spring",
            "    coil.name = \"3-BS-A-2001_Feder\";\n    let bias = spring",
        )
        .replace(
            "    emit assembly(base, lid);\n}",
            "    return assembly(base, lid);\n}\nfn main() {\n    process fdm;\n    let closed = rig(12mm);\n    let open = rig(12.1mm);\n    let repeated = closed;\n    emit closed;\n    emit open;\n    emit repeated;\n}",
        );
    let folder = project_with(&source);
    let name = "3-BS-A-2001_Feder";
    let (code, _, stderr) = run(&folder, &["export", "main.datum", "-o", "prints"]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0209"), "{stderr}");
    assert!(!folder.join("prints").exists());

    let (code, _, stderr) = run(&folder, &["names", "register", "main.datum"]);
    assert_eq!(code, Some(0), "{stderr}");
    let (code, stdout, stderr) = run(&folder, &["names", "list", "main.datum"]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(
        stdout.contains(&format!(
            "{name}  part ×2  main.datum:rig:coil  [registered]"
        )),
        "{stdout}"
    );
    let (code, stdout, stderr) = run(&folder, &["export", "main.datum", "-o", "prints"]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains(&format!("part `{name}` (member `coil`) × 2")),
        "{stdout}"
    );
    let prints = folder.join("prints");
    assert!(prints.join(format!("{name}.step")).is_file());
    assert!(prints.join(format!("{name}.stl")).is_file());
    assert!(!prints.join("printed-coil-1.stl").exists());
    let relaxed = format!("prints/{name}.step");
    let (code, stdout, stderr) = run(&folder, &["inspect", &relaxed]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(stdout.contains("z 0.0000..14.0000"), "{stdout}");
    for view in ["closed", "open"] {
        let assembly = std::fs::read_to_string(prints.join(format!("{view}.step"))).unwrap();
        assert!(assembly.contains(&format!("PRODUCT('{name}'")), "{view}");
    }
    let (code, stdout, stderr) = run(&folder, &["bom", "main.datum"]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(stdout.contains(&format!("{name} — pla")), "{stdout}");
    assert!(
        stdout
            .lines()
            .any(|line| line.trim_start().starts_with('2') && line.contains(name)),
        "{stdout}"
    );
    let (code, stdout, stderr) = run(
        &folder,
        &[
            "export",
            "main.datum",
            "--target",
            "fusion",
            "--fn",
            "rig",
            "--set",
            "gap=12mm",
            "--part",
            name,
            "-o",
            "fusion",
        ],
    );
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains(&format!(
            "component `{name}` (spring at its operating pose)"
        )),
        "{stdout}"
    );
    assert!(folder
        .join(format!("fusion/rig.{name}.fusion.ts"))
        .is_file());
}

#[test]
fn coil_names_conflict_with_other_parts_and_distinct_coils() {
    let source = include_str!("../../../examples/printed_coil_spring.datum");
    let name = "3-BS-A-2001_Feder";
    let insertion = format!(
        "    coil.name = \"{name}\";\n    let other = printed_coil(20mm, 3mm, 1.2mm, 15mm, 5, pla, (0, 0, 1));\n    other.name = \"{name}\";\n    let bias"
    );
    let folder = project_with(&source.replace("    let bias", &insertion));
    let (code, _, stderr) = run(&folder, &["check", "main.datum"]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0203"), "{stderr}");

    let identical_with_other_name = insertion.replace("15mm, 5, pla", "14mm, 5, pla").replace(
        &format!("other.name = \"{name}\""),
        "other.name = \"3-BS-A-2002_Andere\"",
    );
    std::fs::write(
        folder.join("main.datum"),
        source.replace("    let bias", &identical_with_other_name),
    )
    .unwrap();
    let (code, _, stderr) = run(&folder, &["check", "main.datum"]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0202"), "{stderr}");

    let insertion =
        format!("    coil.name = \"{name}\";\n    base.name = \"{name}\";\n    let bias");
    std::fs::write(
        folder.join("main.datum"),
        source.replace("    let bias", &insertion),
    )
    .unwrap();
    let (code, _, stderr) = run(&folder, &["check", "main.datum"]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0203"), "{stderr}");
}
