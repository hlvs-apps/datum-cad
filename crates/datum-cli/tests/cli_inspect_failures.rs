//! `datum inspect`: a requested measurement that fails is an `E0792` on stderr naming the
//! input, the body and the option, the report marks the place, and the exit is `3` — never an
//! uncoded line on stdout with exit `0`. A huge or tiny `--ray` direction is a direction.
//! Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_inspect_failures_{stem}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn write(dir: &Path, name: &str, body: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, body).expect("write file");
    p.display().to_string()
}

fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// An ASCII STL facet.
fn facet(t: [[f64; 3]; 3]) -> String {
    let mut s = String::from("facet normal 0 0 0\n outer loop\n");
    for v in t {
        s.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
    }
    s.push_str(" endloop\nendfacet\n");
    s
}

/// The closed tetrahedron `o`, `o + 10x`, `o + 10y`, `o + 10z` (wound outward).
fn tetra(o: [f64; 3]) -> String {
    let [a, b, c, d] = [
        o,
        [o[0] + 10.0, o[1], o[2]],
        [o[0], o[1] + 10.0, o[2]],
        [o[0], o[1], o[2] + 10.0],
    ];
    [[a, c, b], [a, b, d], [a, d, c], [b, c, d]]
        .into_iter()
        .map(facet)
        .collect()
}

// Value: protects=a body the kernel cannot measure (an STL sliver facet the kernel drops: no
// extent) is an `E0792` on stderr naming the file, the body and the option, the report says
// `not measured (E0792)`, the exit is 3, and `--body` can still select the bodies that measure;
// fails_when=the failure is the uncoded stdout line `cannot measure: …` with exit 0;
// why_new=no test fed inspect a body the kernel cannot measure; seam=none; no_claim=a
// failing `--section` (the same reporting path, no deterministic trigger found).
#[test]
fn a_body_that_cannot_be_measured_is_e0792_and_exit_3() {
    let dir = unique_tmp("sliver");
    // A tetrahedron, then a separate sliver facet: 3 µm high (taller than the sewing tolerance,
    // so a body of its own) over 1 m, which the kernel drops as flat. (A facet of three
    // points on one line is no body at all.)
    let stl = write(
        &dir,
        "part.stl",
        &format!(
            "solid part\n{}{}endsolid part\n",
            tetra([0.0, 0.0, 0.0]),
            facet([[50.0, 0.0, 0.0], [1050.0, 0.0, 0.0], [550.0, 3e-6, 0.0]])
        ),
    );
    let (code, out, err) = run(&["inspect", &stl, "--ray=1,1,1:1,0,0"]);
    assert_eq!(code, Some(3), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("body 2: part #2\n  not measured (E0792)\n"),
        "{out}"
    );
    assert!(!out.contains("cannot measure"), "{out}");
    assert!(
        err.contains(&format!(
            "[E0792] Error: `{stl}` body 2 `part #2`: the body table: survey: the shape has no \
             extent\n"
        )),
        "{err}"
    );
    // The measurable body is still reported in full.
    assert!(out.contains("body 1: part\n  volume 166.6667 mm³"), "{out}");
    assert!(
        out.contains("in material: -1.0000..7.0000 (8.0000)\n"),
        "{out}"
    );
    // Selecting only the measurable body is a clean read.
    let (code, out, err) = run(&["inspect", &stl, "--body", "1"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(!err.contains("E0792"), "{err}");
}

// Value: protects=a `--ray` direction is normalized by its largest component first, so
// `1e200,0,0` and `1e-200,0,0` are the +X direction; fails_when=the length overflows to
// infinity (a zero unit vector, the kernel refusing the ray — printed on stdout with exit 0)
// or underflows to zero (refused as `the direction is zero`, exit 2); why_new=no test used an
// extreme direction; seam=none; no_claim=extreme ray ORIGINS.
#[test]
fn a_huge_or_tiny_ray_direction_is_a_direction() {
    let dir = unique_tmp("dir");
    let src = write(
        &dir,
        "block.datum",
        "fn main() {\n    emit box(30mm, 20mm, 10mm);\n}\n",
    );
    for d in ["1e200,0,0", "1e-200,0,0"] {
        let ray = format!("--ray=-5,5,5:{d}");
        let (code, out, err) = run(&["inspect", &src, &ray]);
        assert_eq!(code, Some(0), "{d}\nstdout:\n{out}\nstderr:\n{err}");
        assert!(
            out.contains(
                "  ray (-5.0000, 5.0000, 5.0000) → (1.0000, 0.0000, 0.0000): 2 crossings\n"
            ),
            "{d}\n{out}"
        );
        assert!(
            out.contains("in material: 5.0000..35.0000 (30.0000)\n"),
            "{d}\n{out}"
        );
    }
}
