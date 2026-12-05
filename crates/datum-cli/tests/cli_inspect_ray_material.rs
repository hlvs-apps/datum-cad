//! `datum inspect --ray`: the stretches of a line between two boundary hits are CLASSIFIED
//! (in material or not), so a hit where the line only touches the body (a tangency) is a
//! touch, never the start or end of a material span. Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_inspect_ray_material_{stem}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn write(dir: &Path, name: &str, body: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, body).expect("write source");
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

/// Two Ø10 lobes (centres x = 0 and x = 18) joined by a low bar: ONE solid.
const LOBES: &str = "fn main() {
    let z: Axis = datum_z();
    let a = cylinder(10.0mm, 10.0mm, z);
    let b = move(cylinder(10.0mm, 10.0mm, z), 18.0mm, 0.0mm, 0.0mm);
    let bar = move(box(18.0mm, 2.0mm, 2.0mm), 0.0mm, -1.0mm, 0.0mm);
    emit fuse(fuse(a, b), bar);
}
";

/// A 30 × 20 × 10 block with a Ø10 bore centred (15, 15): the line y = 10 runs through
/// material and touches the bore from inside at x = 15.
const BORED: &str = "fn main() {
    let z: Axis = datum_z();
    emit cut(box(30.0mm, 20.0mm, 10.0mm), move(cylinder(10.0mm, 10.0mm, z), 15.0mm, 15.0mm, 0.0mm));
}
";

// Value: protects=a line tangent to two lobes of one solid reports two touches and NO material
// (not the empty span between them), and a tangency inside material does not split or
// unbalance the span; fails_when=`--ray` pairs the raw hits as entry / exit (18 mm of
// "material" between the lobes; three hits through the bored block print no span at all);
// why_new=every ray tested crossed the boundary transversally; seam=none; no_claim=a line
// lying IN a face.
#[test]
fn a_tangent_line_touches_and_spans_come_from_the_classified_stretches() {
    let dir = unique_tmp("tangent");
    let lobes = write(&dir, "lobes.datum", LOBES);
    let (code, out, err) = run(&[
        "inspect",
        &lobes,
        "--ray=-20,5,5:1,0,0",
        "--ray=-20,0,5:1,0,0",
    ]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains(
            "  ray (-20.0000, 5.0000, 5.0000) → (1.0000, 0.0000, 0.0000): 0 crossings, 2 touches\n\
             \x20   t 20.0000  at (0.0000, 5.0000, 5.0000)  touch\n\
             \x20   t 38.0000  at (18.0000, 5.0000, 5.0000)  touch\n\
             \x20   in material: none — the line only touches the body\n"
        ),
        "{out}"
    );
    // The same body crossed through both lobes: the two lobes, not the gap.
    assert!(
        out.contains("in material: 15.0000..25.0000 (10.0000), 33.0000..43.0000 (10.0000)\n"),
        "{out}"
    );

    let bored = write(&dir, "bored.datum", BORED);
    let (code, out, err) = run(&["inspect", &bored, "--ray=-5,10,5:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains(": 2 crossings, 1 touch\n"), "{out}");
    assert!(
        out.contains("t 20.0000  at (15.0000, 10.0000, 5.0000)  touch\n"),
        "{out}"
    );
    assert!(
        out.contains("in material: 5.0000..35.0000 (30.0000)\n"),
        "{out}"
    );
}

// Value: protects=a mesh (an STL, which the kernel holds as faces, not a solid) gets the same
// classified answer by ray parity; fails_when=the mesh path still pairs raw hits or cannot
// classify at all; why_new=the classification needs a second path for meshes; seam=none;
// no_claim=open meshes (they bound no volume: `not defined`).
#[test]
fn a_tangent_line_through_a_mesh_is_classified_by_parity() {
    let dir = unique_tmp("mesh");
    let bored = write(&dir, "bored.datum", BORED);
    let stl = dir.join("bored.stl");
    let stl = stl.to_str().expect("utf-8");
    let (code, out, err) = run(&["build", &bored, "-o", stl]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    // y = 5: through the block below the bore — one span, two crossings.
    let (code, out, err) = run(&["inspect", stl, "--ray=-5,5,5:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains(": 2 crossings\n"), "{out}");
    assert!(
        out.contains("in material: 5.0000..35.0000 (30.0000)\n"),
        "{out}"
    );
    // y = 15: through the bore (its facets lie on or inside the true circle) — two spans with
    // the bore between them.
    let (code, out, err) = run(&["inspect", stl, "--ray=-5,15,5:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains(": 4 crossings\n"), "{out}");
    assert!(
        out.contains("in material: 5.0000..15.0") && out.contains("25.0000..35.0000 (10.0000)\n"),
        "{out}"
    );
}
