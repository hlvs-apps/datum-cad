//! `datum inspect` on a body that bounds no volume: an open mesh or a STEP solid missing a
//! face measures no volume (only a closed, coherently oriented shell encloses one), and the
//! report SAYS so — `volume none — 1 open shell (4 unshared edges)` with the area centroid —
//! never a bare `volume 0`. A closed body prints its volume exactly as before. Requires the
//! default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_inspect_open_{stem}_{}",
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

/// An ASCII STL of the box `0..10 × 0..20 × 0..30` (two triangles per side, wound outward),
/// without its top when `open`.
fn box_stl(path: &Path, open: bool) {
    let (x, y, z) = (10.0, 20.0, 30.0);
    // Each side's corners counter-clockwise seen from outside; the top last.
    let mut sides: Vec<[[f64; 3]; 4]> = vec![
        [[0.0, 0.0, 0.0], [0.0, y, 0.0], [x, y, 0.0], [x, 0.0, 0.0]],
        [[0.0, 0.0, 0.0], [x, 0.0, 0.0], [x, 0.0, z], [0.0, 0.0, z]],
        [[0.0, y, 0.0], [0.0, y, z], [x, y, z], [x, y, 0.0]],
        [[0.0, 0.0, 0.0], [0.0, 0.0, z], [0.0, y, z], [0.0, y, 0.0]],
        [[x, 0.0, 0.0], [x, y, 0.0], [x, y, z], [x, 0.0, z]],
        [[0.0, 0.0, z], [x, 0.0, z], [x, y, z], [0.0, y, z]],
    ];
    if open {
        sides.pop();
    }
    let mut s = String::from("solid box\n");
    for c in sides {
        for tri in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
            s.push_str("facet normal 0 0 0\n outer loop\n");
            for v in tri {
                s.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            s.push_str(" endloop\nendfacet\n");
        }
    }
    s.push_str("endsolid box\n");
    std::fs::write(path, s).expect("write STL");
}

// Value: protects=`datum inspect` names a body that bounds no volume (`volume none — 1 open shell (4 unshared edges)`, the centroid marked as the area's) and keeps a closed body's line as it was; fails_when=an open STL or a STEP solid missing one face prints a bare `volume 0.0000 mm³` (since the closed-shell rule), or a closed body gains an open note; why_new=no CLI test inspected an open body; seam=none; no_claim=which face is missing, bodies with closed and open shells together.
#[test]
fn an_open_body_says_it_bounds_no_volume() {
    let dir = unique_tmp("bodies");

    let closed = dir.join("closed.stl");
    box_stl(&closed, false);
    let (code, out, err) = run(&["inspect", closed.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains(
            "  volume 6000.0000 mm³   area 2200.0000 mm²   centroid (5.0000, 10.0000, 15.0000)\n"
        ),
        "{out}"
    );
    assert!(
        !out.contains("none") && !out.contains("left out"),
        "{out}"
    );

    let open = dir.join("open.stl");
    box_stl(&open, true);
    let (code, out, err) = run(&["inspect", open.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    // An STL reads as loose triangles (no shell). Bottom 10x20 + front/back 10x30 +
    // left/right 20x30; the area centroid z = (1800 * 15) / 2000.
    assert!(
        out.contains(
            "  volume none — an open surface of 10 loose faces (4 unshared edges)   \
             area 2000.0000 mm²   area centroid (5.0000, 10.0000, 13.5000)\n"
        ),
        "{out}"
    );
    assert!(!out.contains("volume 0"), "{out}");

    // A STEP solid with one of its six faces dropped from its shell.
    let src = dir.join("block.datum");
    std::fs::write(
        &src,
        "fn main() {\n    emit box(40mm, 30mm, 20mm);\n}\n",
    )
    .expect("write source");
    let step = dir.join("block.step");
    let (code, out, err) = run(&[
        "build",
        src.to_str().expect("utf-8"),
        "-o",
        step.to_str().expect("utf-8"),
    ]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    let text = std::fs::read_to_string(&step).expect("read STEP");
    let i = text.find("CLOSED_SHELL(").expect("a closed shell");
    let close = i + text[i..].find("))").expect("the face list ends");
    let last = i + text[i..close].rfind(',').expect("several faces");
    let bad = dir.join("bad.step");
    std::fs::write(&bad, format!("{}{}", &text[..last], &text[close..])).expect("write STEP");
    let (code, out, err) = run(&["inspect", step.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains("  volume 24000.0000 mm³   area 5200.0000 mm²"), "{out}");
    let (code, out, err) = run(&["inspect", bad.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("  volume none — 1 open shell (4 unshared edges)   area "),
        "{out}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
