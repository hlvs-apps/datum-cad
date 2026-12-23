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

// Value: protects=on a wall that is one long spline face, the stretch of a line in an opening is
// void and the wall behind the opening is material; fails_when=the stretches are told by the
// kernel's own classifier (both ends of the opening are touches and all 100 mm are material), or
// the wall is missed (a line across it "only touches the body"); why_new=issue #53, found in
// review; seam=none; no_claim=none
#[test]
fn a_line_through_an_opening_in_a_long_spline_wall_is_void_there() {
    // The fixture: `jaw` of datum-occt's tests/ray_hits.rs, x = 0 to 100, y from the wall to 7,
    // z = 6 to 8. The wall stands at y = 1.7 and has 100 spans; the poles from x = 61.4 to 63.8
    // are 0.6 mm higher.
    let dir = unique_tmp("opening");
    let step = dir.join("jaw.step");
    let mut gz = flate2::read::GzDecoder::new(&include_bytes!("fixtures/long_wall.step.gz")[..]);
    let mut file = std::fs::File::create(&step).expect("the STEP file");
    std::io::copy(&mut gz, &mut file).expect("unpack the fixture");
    let (code, out, err) = run(&[
        "inspect",
        step.to_str().expect("utf-8"),
        "--ray=-10,1.9,6.313:1,0,0",
        "--ray=62.5,-1,6.313:0,1,0",
    ]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    // (The spline stands at 1.9 for x = 61.2725 and 63.7275, and at x = 62.5 at 2.275.)
    assert!(
        out.contains(
            ": 4 crossings\n\
             \x20   t 10.0000  at (0.0000, 1.9000, 6.3130)\n\
             \x20   t 71.2725  at (61.2725, 1.9000, 6.3130)\n\
             \x20   t 73.7275  at (63.7275, 1.9000, 6.3130)\n\
             \x20   t 110.0000  at (100.0000, 1.9000, 6.3130)\n\
             \x20   in material: 10.0000..71.2725 (61.2725), 73.7275..110.0000 (36.2725)\n"
        ),
        "{out}"
    );
    assert!(
        out.contains("in material: 3.2750..8.0000 (4.7250)\n"),
        "{out}"
    );
}

// Value: protects=a line that only touches a free-form face is answered as the reference says, as
// one right beside it; fails_when=the hit is reported as a crossing, or the line as undecided;
// why_new=AGENTS.md promised a `touch` for every tangency; seam=none; no_claim=which side is taken
#[test]
fn a_line_that_touches_a_free_form_face_is_read_as_one_beside_it() {
    let dir = unique_tmp("oval");
    let oval = "fn main() { process fdm; emit part(); }
fn part() -> Solid { return extrude(ellipse_profile(16mm, 6mm), 8mm, datum_z()); }
";
    let f = write(&dir, "oval.datum", oval);
    let (code, out, err) = run(&["inspect", &f, "--ray=-20,3,4:1,0,0", "--ray=-20,0,4:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    let touching = out
        .split("  ray ")
        .find(|l| l.starts_with("(-20.0000, 3.0000"))
        .expect("the line");
    assert!(
        touching.contains("misses the body") || touching.contains(": 2 crossings\n"),
        "{out}"
    );
    assert!(
        out.contains("in material: 12.0000..28.0000 (16.0000)\n"),
        "{out}"
    );
}
