//! `datum export` of a mechanism prints each file's OWN copy count: files named by their part's
//! base name can share it (`brett`, `brett-2` for boards that differ), and each line's `× N` is
//! the count of that file, never of the first file with the same name. Requires the default
//! `occt` feature.

use std::path::PathBuf;
use std::process::Command;

fn scratch(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "cli_export_copy_counts_{name}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// A mechanism (a `rest` joint) with three spread boards `brett`: two identical, one longer.
const BOARDS: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let table = box(100.0mm, 100.0mm, 5.0mm);
    let plate = box(30.0mm, 30.0mm, 3.0mm);
    rest(provide(table.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
    let brett = [box(30.0mm, 10.0mm, 2.0mm), box(30.0mm, 10.0mm, 2.0mm), box(40.0mm, 10.0mm, 2.0mm)];
    emit assembly(table, plate, ..brett);
}
"#;

// Value: protects=each exported mechanism file's line carries its own copy count when two
// files share a part name (`brett` × 2, then `brett-2` once); fails_when=the count is looked up
// by (name, deliverable), so `brett-2` prints the first `brett`'s × 2; why_new=no test
// exported two different parts of one base name; seam=none; no_claim=the files' contents.
#[test]
fn files_sharing_a_part_name_print_their_own_copy_counts() {
    let dir = scratch("boards");
    let src = dir.join("boards.datum");
    std::fs::write(&src, BOARDS).expect("write source");
    let out_dir = dir.join("out");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "export",
            src.to_str().expect("utf-8"),
            "-o",
            out_dir.to_str().expect("utf-8"),
        ])
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(
        out.status.code(),
        Some(0),
        "stdout:\n{stdout}\nstderr:\n{stderr}"
    );
    let lines: Vec<&str> = stdout
        .lines()
        .filter(|l| l.starts_with("part `brett`"))
        .collect();
    assert_eq!(lines.len(), 2, "{stdout}");
    assert!(
        lines[0].starts_with("part `brett` × 2 (deliverable `assembly`): ")
            && lines[0].contains("brett.step"),
        "{stdout}"
    );
    assert!(
        lines[1].starts_with("part `brett` (deliverable `assembly`): ")
            && lines[1].contains("brett-2.step"),
        "{stdout}"
    );
}
