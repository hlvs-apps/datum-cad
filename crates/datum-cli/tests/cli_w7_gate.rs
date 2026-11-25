//! THE W7 GATE (task T14, record R9 / decision D11): the 8-link stand-in chain end to end
//! through the real `datum` binary — `examples/stand_in_gate.datum`, the stand-in chain
//! (`examples/stand_in_chain.datum`) carrying a realistic chain tension:
//!
//! 1. `datum check` — exit 0: the joints size, the loop closes at the build phase.
//! 2. `datum assembly -o` — exit 0 and the STEP written: every joint proven and RETAINED
//!    unconditionally (snap), the ride closed by the tensioner, no loose parts, no
//!    collisions, a collision-free insertion order — the chain snapped together open ONE
//!    joint at a time, laid in, and shut by one snap with enough tensioner slack.
//! 3. `datum simulate --motion` — exit 0: a whole (proven-period) circulation, every joint
//!    DOF in range, the loop closing, every body clear.
//! 4. `datum simulate` — exit 0: the link's chain-tension case (`joint_tension`, 42 N: a
//!    firm 20 N on a 40 mm crank through the 19.1 mm sprocket pitch radius) PASSES
//!    `safety_factor >= 2` on real gmsh + CalculiX.
//!
//! And the user's story, the NEGATIVE TWIN: the same chain with the original OPEN cups
//! (hardware/cube-conveyor/conveyor/chain.py `_cup`: the cavity continues straight up
//! through the rim as a bore of its own diameter — the printed chain fell apart) is REFUSED
//! before anything is written: the kernel retention cross-check pulls each ball straight out
//! (`E0735`), the cut-open sockets are not the builder's (`E0736`), exit 1, no STEP.
//!
//! The wall time of every step is printed (D12: measured and reported, never asserted). The
//! FEM cache is off, so the FEM step is a real run every time. Like every FEM test these
//! need gmsh + `ccx` (the `datum-tight-fem` image) and FAIL without them (D10).

use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, Instant};

fn gate() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/stand_in_gate.datum")
}

/// A fresh scratch dir under the cargo target dir (never the host's /tmp).
fn scratch(tag: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_w7_gate_{tag}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create the scratch dir");
    dir
}

struct Run {
    code: Option<i32>,
    stdout: String,
    stderr: String,
    wall: Duration,
}

fn run(args: &[&str]) -> Run {
    let start = Instant::now();
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .env("DATUM_FEM_CACHE", "off")
        .output()
        .expect("run datum");
    Run {
        code: out.status.code(),
        stdout: String::from_utf8_lossy(&out.stdout).into_owned(),
        stderr: String::from_utf8_lossy(&out.stderr).into_owned(),
        wall: start.elapsed(),
    }
}

fn shown(r: &Run) -> String {
    format!(
        "exit {:?}\nstdout:\n{}\nstderr:\n{}",
        r.code, r.stdout, r.stderr
    )
}

/// Error / warning codes in a run's stderr (`[E0735]`, `[W0805]`, …).
fn codes(stderr: &str) -> Vec<String> {
    let mut out: Vec<String> = stderr
        .match_indices('[')
        .filter_map(|(i, _)| {
            let tag: String = stderr[i + 1..].chars().take(5).collect();
            let ok = tag.len() == 5
                && (tag.starts_with('E') || tag.starts_with('W'))
                && tag[1..].chars().all(|c| c.is_ascii_digit())
                && stderr[i + 6..].starts_with(']');
            ok.then_some(tag)
        })
        .collect();
    out.sort();
    out.dedup();
    out
}

const TOOLS: &str = "the FEM step needs gmsh and CalculiX `ccx` (apt install gmsh calculix-ccx, \
                     or the datum-tight-fem image) — D10: it fails, never skips";

#[test]
fn the_stand_in_chain_passes_the_gate_end_to_end() {
    let file = gate();
    let f = file.to_str().unwrap();
    let dir = scratch("gate");
    let step = dir.join("chain.step");
    let mut timings: Vec<(&str, Duration)> = Vec::new();

    // 1. check
    let r = run(&["check", f]);
    timings.push(("check", r.wall));
    assert_eq!(r.code, Some(0), "{}", shown(&r));
    assert!(codes(&r.stderr).is_empty(), "no E/W codes: {}", shown(&r));
    assert!(r.stdout.contains("1 obligation deferred"), "{}", shown(&r));

    // 2. assembly (and its STEP: the joint proofs run BEFORE the write, D13)
    let r = run(&["assembly", f, "-o", step.to_str().unwrap()]);
    timings.push(("assembly -o", r.wall));
    assert_eq!(r.code, Some(0), "{}", shown(&r));
    let out = &r.stdout;
    assert!(
        out.contains("joint proofs: 8 joint(s) — 8 passed, 0 failed, 0 indeterminate"),
        "{out}"
    );
    assert_eq!(
        out.matches("retention     UNCONDITIONAL (snap)").count(),
        8,
        "every joint retained unconditionally:\n{out}"
    );
    for want in [
        "RIDE #0: 8 links, pitch 26 mm, closed at the build phase",
        "no loose parts",
        "0 colliding, 0 indeterminate",
        "ORDERED: a collision-free insertion order exists",
        // One snap at a time (never a ball link pressed into two sockets at once): the chain
        // is snapped together OPEN, laid into the track and shut by one closing snap with the
        // tensioner at its slack end — with enough slack for that snap's stroke.
        "snapped together open one joint at a time (7 snaps, each clear)",
        "closed by one snap at the tensioner's slack end",
        "assembled open and closed by one snap at the slack end",
    ] {
        assert!(out.contains(want), "missing `{want}`:\n{out}");
    }
    assert!(!out.contains("FAIL"), "{out}");
    assert!(
        std::fs::metadata(&step).is_ok_and(|m| m.len() > 0),
        "the assembled STEP is written"
    );

    // 3. simulate --motion: a whole circulation
    let r = run(&["simulate", "--motion", f]);
    timings.push(("simulate --motion", r.wall));
    assert_eq!(r.code, Some(0), "{}", shown(&r));
    let out = &r.stdout;
    for want in [
        "MOTION: ride #0 — 8 links, pitch 26.000 mm",
        "span: the link pattern's period",
        "K1→K2  tilt",
        "K1→K2  twist",
        "K2→K1  tilt",
        "K2→K1  twist",
        "tensioner: closing travel sampled",
        "0 colliding, 0 undecided",
        "verdict: PASS",
    ] {
        assert!(out.contains(want), "missing `{want}`:\n{out}");
    }
    assert!(!out.contains("FAIL"), "{out}");

    // 4. simulate: the link's chain-tension FEM case
    let r = run(&["simulate", f]);
    timings.push(("simulate (FEM)", r.wall));
    assert_eq!(r.code, Some(0), "{TOOLS}\n{}", shown(&r));
    let out = &r.stdout;
    assert!(
        out.contains("PASS: safety_factor(b1, tension) >= 2"),
        "{TOOLS}\n{out}"
    );
    assert!(
        out.contains("FEM obligations: 1 passed, 0 failed, 0 indeterminate"),
        "{out}"
    );
    // The bearing patches really select the balls' contact surfaces (never ~0 MPa on a
    // load on nothing), and the force is the tension along the link (rear → front = +X).
    assert!(out.contains("fixture `b1r` selects"), "{out}");
    assert!(out.contains("force `b1f` selects"), "{out}");
    assert!(out.contains("applies (42, 0, 0) N"), "{out}");

    eprintln!("W7 gate — wall clock per step (D12: measured, not asserted):");
    for (step, t) in &timings {
        eprintln!("  {step:<18} {:>8.2} s", t.as_secs_f64());
    }
    eprintln!("FEM report:\n{out}");
}

/// The gate fixture with its cup links' sockets bored open the way the user's printed
/// chain was (chain.py `_cup`: `cyl(CUP_R_IN, HEAD_Z, CUP_RIM + 1)` — a bore of the cavity's
/// diameter from the ball centre up through the rim).
fn open_cup_twin() -> String {
    let src = std::fs::read_to_string(gate()).expect("read the gate fixture");
    let twin = src.replace(
        "    return (fuse(fuse(bar, rear), front), rear, front);\n}\n\n/// A ball link",
        "    // The user's printed OPEN cup: the cavity (Ø14.6 mm = 14 mm + 2 × 0.3 mm running\n    \
         // clearance) continues straight up through the rim.\n    \
         let bore = cylinder(14.6mm, 30mm, datum_z());\n    \
         let open = fuse(move(bore, 0mm, 0mm, zc), move(bore, pitch, 0mm, zc));\n    \
         return (cut(fuse(fuse(bar, rear), front), open), rear, front);\n}\n\n/// A ball link",
    );
    assert_ne!(twin, src, "the twin must differ from the gate fixture");
    twin
}

#[test]
fn the_open_cup_chain_is_refused_and_nothing_is_written() {
    let dir = scratch("twin");
    let file = dir.join("open_cups.datum");
    std::fs::write(&file, open_cup_twin()).expect("write the twin");
    let f = file.to_str().unwrap();
    let step = dir.join("chain.step");
    let mut timings: Vec<(&str, Duration)> = Vec::new();

    // `check` reads the builder's analytic proofs (the cut comes after the builder) ...
    let r = run(&["check", f]);
    timings.push(("check", r.wall));
    assert_eq!(r.code, Some(0), "{}", shown(&r));

    // ... the kernel proofs run before ANY write and refuse the open cups.
    let r = run(&["assembly", f, "-o", step.to_str().unwrap()]);
    timings.push(("assembly -o", r.wall));
    assert_eq!(r.code, Some(1), "{}", shown(&r));
    let found = codes(&r.stderr);
    assert!(
        found.contains(&"E0735".to_string()),
        "the retention cross-check pulls the ball out of the open cup (E0735), got {found:?}\n{}",
        shown(&r)
    );
    assert!(
        found.contains(&"E0736".to_string()),
        "the cut-open socket is not the builder's (E0736), got {found:?}"
    );
    assert!(
        r.stderr.contains("pulls straight out") || r.stderr.contains("not blocked"),
        "{}",
        shown(&r)
    );
    assert!(
        !step.exists(),
        "a refused chain writes nothing (D13): {}",
        step.display()
    );
    assert_eq!(
        std::fs::read_dir(&dir)
            .expect("read the scratch dir")
            .count(),
        1,
        "only the source in the scratch dir"
    );

    eprintln!("W7 gate negative twin (open cups) — wall clock per step:");
    for (step, t) in &timings {
        eprintln!("  {step:<18} {:>8.2} s", t.as_secs_f64());
    }
}
