//! The PRUNED insertion-order search (`datum_core::insertion`, "The pruned search")
//! through the real CLI. `cli_every_design.rs` checks that `datum assembly` prints the same
//! report, byte for byte, under it (the default) and under the exhaustive reference
//! (`DATUM_INSERTION_EXHAUSTIVE=1`) on every design; here:
//!
//! The verdict and the order are the same whatever the operand order of a `glue` or which
//! glue line comes first (a part leaves along any of its connectors' mate axes, both ways).
//!
//! And it SCALES: a 64-link chain and a 64-link stair assemble within a generous bound
//! (the exhaustive search was O(N³·S) kernel booleans — ~7 minutes at N = 32 — so a
//! regression to it fails the bound by orders of magnitude). Requires the default
//! `occt` feature.

use std::path::Path;
use std::process::Command;
use std::time::{Duration, Instant};

mod designs;

use designs::{glue_order_fixtures, link_fixture, shim_fixtures, workspace};

/// One `datum assembly` run: (exit code, stdout, stderr, wall time).
fn assemble(path: &Path) -> (Option<i32>, String, String, Duration) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    // The search must really run (never a gate verdict cached by another test).
    c.env("DATUM_GATE_CACHE", "off");
    c.env_remove("DATUM_INSERTION_EXHAUSTIVE");
    let started = Instant::now();
    let out = c.output().expect("run datum assembly");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
        started.elapsed(),
    )
}

/// The verdict lines (`ORDERED:` / `NO-ORDER:` / `INDETERMINATE:` and `insertion order:`)
/// of one `datum assembly` run, with its exit code.
fn verdict(path: &Path) -> (Option<i32>, Vec<String>) {
    let (code, out, _, _) = assemble(path);
    let lines = out
        .lines()
        .filter(|l| {
            [
                "ORDERED: ",
                "NO-ORDER: ",
                "INDETERMINATE: ",
                "insertion order: ",
            ]
            .iter()
            .any(|p| l.starts_with(p))
        })
        .map(str::to_string)
        .collect();
    (code, lines)
}

#[test]
fn the_verdict_does_not_depend_on_glue_operand_or_declaration_order() {
    let dir = designs::scratch("cli_insertion_search");
    let (frames, corners) = glue_order_fixtures(&dir);
    for (group, want_order) in [
        (
            frames,
            "insertion order: part #0 (ground) -> part #2 -> part #1 -> part #3",
        ),
        (corners, "insertion order: part #0 (ground) -> part #1"),
    ] {
        for path in &group {
            let (code, lines) = verdict(path);
            assert_eq!(code, Some(0), "{}: {lines:?}", path.display());
            assert!(
                lines.iter().any(|l| l.starts_with("ORDERED: "))
                    && lines.iter().any(|l| l == want_order),
                "{}: {lines:?}",
                path.display()
            );
        }
    }
    for path in shim_fixtures(&dir) {
        // (Straight up or down it would pass through material: only the path from the side is
        // an order.)
        let (code, out, _, _) = assemble(&path);
        assert_eq!(code, Some(0), "{}:\n{out}", path.display());
        assert!(
            out.contains("ORDERED: ") && out.contains("Guide `shim` through these poses"),
            "{}: the shim's way in from the side was missed:\n{out}",
            path.display()
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_64_link_chain_and_stair_assemble_within_a_generous_bound() {
    // The exhaustive search needed ~1 h here (O(N³·S) booleans); the pruned one takes
    // seconds. 60 s per run (debug build) catches a regression to the cubic search with
    // a wide margin for a loaded machine.
    let dir = designs::scratch("cli_insertion_search");
    for stair in [false, true] {
        let path = link_fixture(&dir, 64, stair);
        let (code, out, err, took) = assemble(&path);
        eprintln!("{}: {took:?}", path.display());
        assert_eq!(code, Some(0), "{}: {out}\n{err}", path.display());
        assert!(
            out.lines().any(|l| l.starts_with("ORDERED: ")),
            "{}: no insertion order found:\n{out}",
            path.display()
        );
        assert!(
            took < Duration::from_secs(60),
            "{}: `datum assembly` took {took:?} (bound 60 s) — the insertion-order search \
             no longer scales",
            path.display()
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}
