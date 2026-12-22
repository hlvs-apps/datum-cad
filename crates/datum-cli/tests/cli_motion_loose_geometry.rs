//! The motion sweep against a still body that holds NON-SOLID geometry (an imported surface
//! model: open sheets, closed free shells) beside its solids, through the real CLI. Such a
//! body has no collision mesh of its own; where its kernel probes measure its clip and all of
//! that geometry lies provably outside the clip box, the mesh of its solids judges the poses
//! inside the clip box (`datum_core::motion_check`'s `PairMeshes`). The report is the same,
//! byte for byte, as with every sample measured by the kernel (`DATUM_MESH_COLLISION=off`):
//! with a sheet far from the sweep (the solids' mesh judges), across it (the kernel cannot
//! measure the sheet: never passed on the meshes) and with a closed free shell round it.
//! Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_motion_loose_{name}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// The frame — a 10 mm rod 120 mm high standing on a 200 mm plate, one solid — with the
/// non-solid geometry `sheets` (flat 4-pole patches: loose faces) and `shells` (watertight
/// STLs: closed shells, no solid) beside it, written as ONE STEP model.
fn frame_step(dir: &Path, name: &str, sheets: &[[[f64; 3]; 4]], shells: &[&Path]) -> PathBuf {
    let mut b = OcctBackend::new();
    let rod = b.cylinder(10.0, 120.0).expect("rod");
    let plate = b.box3(200.0, 200.0, 5.0).expect("plate");
    let plate = b.translate(plate, -100.0, -100.0, -5.0).expect("move");
    let mut members = vec![b.fuse(rod, plate).expect("fuse")];
    for corners in sheets {
        members.push(b.surface_patch(2, corners).expect("patch"));
    }
    for stl in shells {
        members.push(b.import_stl(stl).expect("import STL").0);
    }
    let frame = b.compound(&members).expect("compound");
    let path = dir.join(format!("{name}.step"));
    b.write_step(frame, &path).expect("write STEP");
    path
}

/// A watertight ASCII STL of the box `lo..hi`: read back a closed shell with no solid.
fn shell_stl(path: &Path, lo: [f64; 3], hi: [f64; 3]) {
    let [x0, y0, z0] = lo;
    let [x1, y1, z1] = hi;
    let sides: [([[f64; 3]; 4], [f64; 3]); 6] = [
        (
            [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]],
            [0.0, 0.0, -1.0],
        ),
        (
            [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
            [0.0, 0.0, 1.0],
        ),
        (
            [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
            [0.0, -1.0, 0.0],
        ),
        (
            [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]],
            [0.0, 1.0, 0.0],
        ),
        (
            [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]],
            [-1.0, 0.0, 0.0],
        ),
        (
            [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
            [1.0, 0.0, 0.0],
        ),
    ];
    let mut s = String::from("solid shell\n");
    for (c, n) in sides {
        for tri in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
            s.push_str(&format!(
                "facet normal {} {} {}\n outer loop\n",
                n[0], n[1], n[2]
            ));
            for v in tri {
                s.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            s.push_str(" endloop\nendfacet\n");
        }
    }
    s.push_str("endsolid shell\n");
    std::fs::write(path, s).expect("write STL");
}

/// A ring sliding (`rail`, 5..60 mm) on the rod of the imported frame (`frame_step`).
const RING_ON_ROD: &str = r#"
struct S { d: Length }
import_geometry frame "FRAME.step";
fn main() {
    process fdm;
    let ring = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let g = provide(frame.guide, S { d: 10mm }, cylinder(10mm, 120mm, datum_z()));
    let c = provide(ring.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    rail(g, c, 5mm, 60mm, 20mm);
    let demo = assembly(frame, ring);
    emit demo;
}
"#;

/// `datum assembly <path>` with the meshes on or off and the profile on: (exit code, stdout,
/// the motion kernel probe count).
fn assemble(path: &Path, meshes: bool) -> (Option<i32>, String, u64) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("assembly")
        .arg(path)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .env_remove("DATUM_MESH_DEBUG")
        .env("DATUM_MESH_COLLISION", if meshes { "on" } else { "off" })
        .output()
        .expect("run datum assembly");
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    // "… ; N motion kernel probes, T s" (the process totals, on the last such line).
    let probes = stderr
        .lines()
        .rfind(|l| l.contains("motion kernel probes"))
        .and_then(|l| {
            let head = l.split(" motion kernel probes").next()?;
            head.rsplit(' ').next()?.parse().ok()
        })
        .unwrap_or_else(|| panic!("no motion kernel probe count on stderr:\n{stderr}"));
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        probes,
    )
}

/// The design on the frame `name.step`, written to `dir`.
fn design(dir: &Path, name: &str) -> PathBuf {
    let p = dir.join(format!("{name}.datum"));
    std::fs::write(&p, RING_ON_ROD.replace("FRAME", name)).expect("write the design");
    p
}

// Value: protects=a still body with non-solid geometry is judged on the mesh of its solids only where that geometry provably stays out of the clip the kernel would measure — the report byte-identical to the kernel's on every sample, with a sheet far from the sweep (judged on the meshes: fewer kernel probes), a sheet across the sweep (the kernel cannot measure it: the same verdict, never passed on the meshes) and a closed free shell round the sweep (the shell not dropped: the kernel's); fails_when=the solids' mesh judges a pose whose clip holds a sheet or that a closed shell surrounds (INDETERMINATE or a collision becomes a PASS), or the far sheet still sends every sample to the kernel; why_new=the Verschalung's elevator reference (#220), a surface model, sent all its motion samples to the kernel; seam=pair_meshes → OcctBackend::solids_collision_mesh; no_claim=does not prove the mesh judge itself (cli_mesh_collision's parity).
#[test]
fn a_still_body_with_loose_geometry_reports_what_the_kernel_reports() {
    let dir = scratch("cases");
    // A sheet far from the ring's sweep, one across it (the ring passes through it), and a
    // closed shell round the whole sweep (the rod passing through its floor and lid).
    let far = [
        [60.0, -10.0, 50.0],
        [80.0, -10.0, 50.0],
        [60.0, 10.0, 50.0],
        [80.0, 10.0, 50.0],
    ];
    let across = [
        [7.0, -4.0, 40.0],
        [30.0, -4.0, 40.0],
        [7.0, 4.0, 40.0],
        [30.0, 4.0, 40.0],
    ];
    let stl = dir.join("shell.stl");
    shell_stl(&stl, [-30.0, -30.0, 2.0], [30.0, 30.0, 100.0]);
    frame_step(&dir, "far", &[far], &[]);
    frame_step(&dir, "across", &[far, across], &[]);
    frame_step(&dir, "shell", &[far], &[&stl]);
    let far = design(&dir, "far");
    let across = design(&dir, "across");
    let shell = design(&dir, "shell");
    for (path, judged) in [(&far, true), (&across, false), (&shell, false)] {
        let (code_m, out_m, probes_m) = assemble(path, true);
        let (code_k, out_k, probes_k) = assemble(path, false);
        assert!(
            out_m.contains("motion of rail #0"),
            "{}: no motion sweep:\n{out_m}",
            path.display()
        );
        assert_eq!(out_m, out_k, "{}: the reports differ", path.display());
        assert_eq!(code_m, code_k, "{}", path.display());
        if judged {
            assert!(
                probes_m < probes_k,
                "{}: the solids' mesh judged nothing ({probes_m} vs {probes_k} probes)",
                path.display()
            );
        } else {
            assert_eq!(
                probes_m,
                probes_k,
                "{}: a sample the kernel must measure went to the meshes",
                path.display()
            );
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// A ring sliding (`rail`, 20..70 mm) on a rod of its own that stands on the imported frame
/// (`frame_step`), 60 mm from the frame's rod and above its plate.
const RING_BESIDE_FRAME: &str = r#"
struct S { d: Length }
import_geometry frame "FRAME.step";
fn main() {
    process fdm;
    let rod = move(cylinder(10mm, 120mm, datum_z()), 60mm, 0mm, 0mm);
    let foot = move(cylinder(10mm, 1mm, datum_z()), 60mm, 0mm, 0mm);
    glue(provide(frame.top, S { d: 10mm }, foot), provide(rod.foot, S { d: 10mm }, foot));
    let ring = move(cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z())), 60mm, 0mm, 0mm);
    let g = provide(rod.guide, S { d: 10mm }, rod);
    let c = provide(ring.bore, S { d: 10.8mm }, move(cylinder(10.8mm, 10mm, datum_z()), 60mm, 0mm, 0mm));
    rail(g, c, 20mm, 70mm, 30mm);
    let demo = assembly(frame, rod, ring);
    emit demo;
}
"#;

// Value: protects=a part that runs through a lone sheet of an import is not passed;
// fails_when=the clip of the still body holds nothing but the sheet, and its volume of 0 is read
// as "nothing is there"; why_new=the sheets above lie in a clip that holds some of the solid too;
// seam=clip_still, holds_nothing; no_claim=whether the kernel can measure a sheet
#[test]
fn a_part_that_runs_through_a_lone_sheet_is_not_passed() {
    let dir = scratch("lone");
    // Across the ring's way, the frame's solid far outside the clip.
    let lone = [
        [66.0, -4.0, 55.0],
        [90.0, -4.0, 55.0],
        [66.0, 4.0, 55.0],
        [90.0, 4.0, 55.0],
    ];
    frame_step(&dir, "lone", &[lone], &[]);
    frame_step(&dir, "none", &[], &[]);
    let write = |name: &str| {
        let p = dir.join(format!("{name}.datum"));
        std::fs::write(&p, RING_BESIDE_FRAME.replace("FRAME", name)).expect("write the design");
        p
    };
    for meshes in [true, false] {
        let (_, out, _) = assemble(&write("none"), meshes);
        assert!(
            out.contains("PASS: motion of rail #0"),
            "meshes {meshes}:\n{out}"
        );
        let (code, out, _) = assemble(&write("lone"), meshes);
        assert!(
            out.contains("INDETERMINATE: motion of rail #0") && code != Some(0),
            "meshes {meshes}: exit {code:?}\n{out}"
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}
