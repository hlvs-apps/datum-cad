//! `datum inspect` on an STL holding SEVERAL bodies: each connected mesh component
//! (triangles sharing a corner) is its own body — a cavity shell inside one is part of it, a
//! zero-area facet none — ordered by its lowest corner, measured on its own, and `--body N`
//! selects it. Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_inspect_stl_bodies_{stem}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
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

/// The ASCII STL facets of the box `o .. o + s` (two triangles per side, wound outward).
fn box_facets(o: [f64; 3], s: [f64; 3]) -> String {
    let p = |dx: f64, dy: f64, dz: f64| [o[0] + dx * s[0], o[1] + dy * s[1], o[2] + dz * s[2]];
    let sides = [
        [p(0., 0., 0.), p(0., 1., 0.), p(1., 1., 0.), p(1., 0., 0.)],
        [p(0., 0., 0.), p(1., 0., 0.), p(1., 0., 1.), p(0., 0., 1.)],
        [p(0., 1., 0.), p(0., 1., 1.), p(1., 1., 1.), p(1., 1., 0.)],
        [p(0., 0., 0.), p(0., 0., 1.), p(0., 1., 1.), p(0., 1., 0.)],
        [p(1., 0., 0.), p(1., 1., 0.), p(1., 1., 1.), p(1., 0., 1.)],
        [p(0., 0., 1.), p(1., 0., 1.), p(1., 1., 1.), p(0., 1., 1.)],
    ];
    let mut s = String::new();
    for c in sides {
        for tri in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
            s.push_str("facet normal 0 0 0\n outer loop\n");
            for v in tri {
                s.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            s.push_str(" endloop\nendfacet\n");
        }
    }
    s
}

fn body_block<'a>(out: &'a str, header: &str) -> &'a str {
    let i = out
        .find(header)
        .unwrap_or_else(|| panic!("no `{header}` in:\n{out}"));
    let rest = &out[i..];
    match rest[1..].find("\nbody ") {
        Some(j) => &rest[..j + 1],
        None => rest,
    }
}

// Value: protects=an STL of two disconnected meshes is two bodies (each its own volume,
// centroid and box; the one with the lowest corner first, whatever the file order) and
// `--body 2` reports only the second; fails_when=the STL path treats the whole triangle
// model as ONE body (combined centroid and bounds, `--body 2` exit 2) or orders the bodies by
// file order; why_new=no test inspected a multi-body STL; seam=none; no_claim=meshes touching
// at a corner only (one body by the corner rule), binary STL (datum-core unit-tests it).
#[test]
fn an_stl_of_two_meshes_is_two_bodies_and_body_2_selects_the_second() {
    let dir = unique_tmp("boxes");
    let stl = dir.join("pair.stl");
    // The FAR box first in the file: the order is still the lowest corner's.
    std::fs::write(
        &stl,
        format!(
            "solid pair\n{}{}endsolid pair\n",
            box_facets([50.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
            box_facets([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]),
        ),
    )
    .expect("write STL");
    let path = stl.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains(": 2 bodies (STL)\n"), "{out}");
    let one = body_block(&out, "body 1: pair\n");
    assert!(
        one.contains(
            "  volume 6000.0000 mm³   area 2200.0000 mm²   centroid (5.0000, 10.0000, 15.0000)\n"
        ),
        "{one}"
    );
    assert!(
        one.contains("box x 0.0000..10.0000  y 0.0000..20.0000  z 0.0000..30.0000"),
        "{one}"
    );
    let two = body_block(&out, "body 2: pair #2\n");
    assert!(
        two.contains(
            "  volume 64.0000 mm³   area 96.0000 mm²   centroid (52.0000, 2.0000, 2.0000)\n"
        ),
        "{two}"
    );
    assert!(
        two.contains("box x 50.0000..54.0000  y 0.0000..4.0000  z 0.0000..4.0000"),
        "{two}"
    );

    let (code, out, err) = run(&["inspect", path, "--body", "2", "--ray", "0,2,2:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains(": 2 bodies (STL)\n") && out.contains("body 2: pair #2\n"),
        "{out}"
    );
    assert!(
        !out.contains("body 1:") && !out.contains("6000.0000"),
        "{out}"
    );
    assert!(out.contains("centroid (52.0000, 2.0000, 2.0000)"), "{out}");
    // `--body 3` names the two bodies there are.
    let (code, _, err) = run(&["inspect", path, "--body", "3"]);
    assert_eq!(code, Some(2), "{err}");
    assert!(err.contains("has 2 bodies"), "{err}");
}

// Value: protects=the checked-in `artifacts/gear_pair.stl` (two meshed gears) reads as its two
// gears — the small one at the origin first, the large one at x = 48 second — and `--body 2`
// is the large gear alone; fails_when=the STL is measured as one combined body (centroid
// x 37.3970, `--body 2` exit 2); why_new=the review repro, on the real file; seam=none;
// no_claim=the gears' tooth geometry.
#[test]
fn the_gear_pair_stl_is_its_two_gears() {
    let gear_pair = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../artifacts/gear_pair.stl");
    let path = gear_pair.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains(": 2 bodies (STL)\n"), "{out}");
    let one = body_block(&out, "body 1: gear_pair\n");
    assert!(one.contains("centroid (0.0000, 0.0000, 3.0000)"), "{one}");
    assert!(one.contains("box x -18.7886..19.0000"), "{one}");
    let two = body_block(&out, "body 2: gear_pair #2\n");
    assert!(two.contains("centroid (48.0000, 0.0000, 3.0000)"), "{two}");
    assert!(two.contains("box x 15.1027..81.0000"), "{two}");

    let (code, out, err) = run(&["inspect", path, "--body", "2"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("body 2: gear_pair #2\n") && !out.contains("body 1:"),
        "{out}"
    );
    assert!(out.contains("centroid (48.0000, 0.0000, 3.0000)"), "{out}");
}

/// The ASCII STL facets of the box `o .. o + s` wound INWARD (a cavity's shell).
fn cavity_facets(o: [f64; 3], s: [f64; 3]) -> String {
    let mut out = String::new();
    let mut corners: Vec<&str> = Vec::new();
    let outward = box_facets(o, s);
    for line in outward.lines() {
        if line.trim_start().starts_with("vertex") {
            corners.push(line);
            if corners.len() == 3 {
                for c in [corners[0], corners[2], corners[1]] {
                    out.push_str(c);
                    out.push('\n');
                }
                corners.clear();
            }
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    out
}

// Value: protects=a 10 mm cube with a 4 mm internal cavity (an inward shell, written FIRST)
// is ONE body of 936 mm³ whose void is not material on a ray through it; fails_when=every
// connected mesh component is its own body (2 bodies: the cube at 1000 mm³ and the void at
// 64 mm³ "in material", exit 0); why_new=no test inspected a hollow STL; seam=none;
// no_claim=a cavity wound outward (an overlapping solid, datum-core unit-tests it).
#[test]
fn a_hollow_cube_stl_is_one_body_and_its_void_is_not_material() {
    let dir = unique_tmp("hollow");
    let stl = dir.join("hollow.stl");
    std::fs::write(
        &stl,
        format!(
            "solid hollow\n{}{}endsolid hollow\n",
            cavity_facets([3.0, 3.0, 3.0], [4.0, 4.0, 4.0]),
            box_facets([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]),
        ),
    )
    .expect("write STL");
    let path = stl.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path, "--ray=-5,5,5:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        !out.contains("2 bodies") && !out.contains("body 2"),
        "{out}"
    );
    assert!(out.contains("  volume 936.0000 mm³"), "{out}");
    assert!(
        out.contains("in material: 5.0000..8.0000 (3.0000), 12.0000..15.0000 (3.0000)\n"),
        "{out}"
    );
}

// Value: protects=a zero-area facet (three distinct corners on one line, far from the mesh)
// makes no body: the box stays one body; fails_when=the split keeps any facet with three
// distinct corners (the collinear facet a second body, staged and read on its own);
// why_new=only coincident corners were dropped before; seam=none; no_claim=slivers taller
// than the kernel's sewing tolerance.
#[test]
fn a_zero_area_facet_is_no_body() {
    let dir = unique_tmp("flat");
    let stl = dir.join("flat.stl");
    std::fs::write(
        &stl,
        format!(
            "solid flat\n{}facet normal 0 0 0\n outer loop\n  vertex 50 0 0\n  vertex 51 1 1\n  \
             vertex 53 3 3\n endloop\nendfacet\nendsolid flat\n",
            box_facets([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]),
        ),
    )
    .expect("write STL");
    let path = stl.to_str().expect("utf-8");
    let (code, out, err) = run(&["inspect", path]);
    assert!(
        !out.contains("2 bodies") && !out.contains("body 2"),
        "{out}\n{err}"
    );
    assert!(
        out.contains("  volume 6000.0000 mm³"),
        "stdout:\n{out}\nstderr:\n{err}"
    );
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
}
