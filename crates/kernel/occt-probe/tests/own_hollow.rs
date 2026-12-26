// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! A body with free-form walls that stands exactly in its own hollow: they share nothing, and joined they fill the block.

use std::process::Command;

fn volume(op: &str, a: &str, b: &str) -> f64 {
    let out = Command::new(env!("CARGO_BIN_EXE_occt-probe")).args(["ds", op, a, b, "last"]).output().unwrap();
    let out = String::from_utf8(out.stdout).unwrap() + &String::from_utf8(out.stderr).unwrap();
    let line = out.lines().find_map(|l| l.strip_prefix("exact ")).unwrap_or_else(|| panic!("{op} of {a} and {b}: {out}"));
    line.parse().unwrap()
}

#[test]
fn a_body_in_its_own_hollow() {
    let outline = "(move 8 0 0 (splineface 5 0 2 4 -3 5 -5 -1 -2 -5 3 -4))";
    let bodies = [
        "(loft 0 0 5 9 (ellface 5 3) (rot 0 0 1 20 (ellface 4 3)) (rot 0 0 1 -10 (ellface 5 4)))".to_string(),
        "(ering 12 3 4 360)".to_string(),
        "(nurbs (sphere 5))".to_string(),
        format!("(extrude 9 {outline})"),
        format!("(revolve 200 {outline})"),
    ];
    for body in bodies {
        let hollow = format!("(cut (move -20 -20 -20 (box 40 40 40)) {body})");
        // In its place, both at a crooked place, and off by less than the tolerance.
        for (put, by) in [("move 0 0 0", 0.0), ("rot 1 2 3 40", 0.0), ("move 3 1 2", 2e-8)] {
            let (a, b) = (format!("(move {by} 0 {by} ({put} {body}))"), format!("({put} {hollow})"));
            let (both, all) = (volume("common", &a, &b), volume("fuse", &a, &b));
            assert!(both.abs() < 1e-3 && (all - 64000.0).abs() < 1e-3, "{body} at {put} by {by}: {both} {all}");
        }
    }
}
