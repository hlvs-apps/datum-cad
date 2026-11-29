//! `datum build -o` never loses the file already at the output path: a failed write leaves
//! it as it was, a successful one replaces it whole (the kernel writes a temporary file next
//! to it, moved over it only after the write succeeded). Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_build_keeps_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// `datum build <src> -o <out>` (geometry cache off): (exit code, stdout, stderr).
fn build(src: &Path, out: &Path) -> (Option<i32>, String, String) {
    let o = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            src.to_str().expect("utf-8"),
            "-o",
            out.to_str().expect("utf-8"),
        ])
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    (
        o.status.code(),
        String::from_utf8_lossy(&o.stdout).into_owned(),
        String::from_utf8_lossy(&o.stderr).into_owned(),
    )
}

fn set_readonly(path: &Path, ro: bool) {
    let mut perm = std::fs::metadata(path).expect("stat").permissions();
    perm.set_readonly(ro);
    std::fs::set_permissions(path, perm).expect("chmod");
}

/// The file names in `dir`, sorted.
fn files_in(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .expect("read dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    v.sort();
    v
}

/// A union deliverable: `build -o x.step` writes it through the NAMED STEP writer.
const LAYOUT: &str = r#"
fn pin() -> Solid { return cylinder(4mm, 10mm, datum_z()); }
fn plate() -> Solid { return box(40mm, 20mm, 3mm); }
fn main() {
    let p = pin();
    let stifte = [move(p, 5mm + i * 10mm, 10mm, 3mm) for i in 0..3];
    let grundplatte = plate();
    let deckel = move(plate(), 0mm, 0mm, 13mm);
    emit union(grundplatte, union(..stifte), deckel);
}
"#;

// Value: protects=a failed `datum build -o` keeps the user's existing output file (the named STEP writer unlinked a read-only destination it could not open, the plain one too); fails_when=a writer removes or truncates its destination after a failed write; why_new=no CLI test built over an existing output that could not be written; seam=none; no_claim=a read-only DIRECTORY, or root (who may write read-only files).
#[test]
fn a_failed_build_keeps_a_read_only_output_and_a_good_one_replaces_it() {
    let dir = unique_tmp("readonly");
    let src = dir.join("layout.datum");
    std::fs::write(&src, LAYOUT).expect("write source");
    for name in ["layout.step", "layout.stl"] {
        let out = dir.join(name);
        let before = format!("the user's own {name}\n").into_bytes();
        std::fs::write(&out, &before).expect("seed output");
        set_readonly(&out, true);
        let enforced = std::fs::OpenOptions::new().write(true).open(&out).is_err();
        if !enforced {
            // Root writes read-only files: there is no failed write to keep the file through.
            eprintln!("skipped the read-only half for {name}: the read-only bit is not enforced for this user (root)");
            set_readonly(&out, false);
        } else {
            let (code, stdout, stderr) = build(&src, &out);
            let after = std::fs::read(&out).ok();
            if out.exists() {
                set_readonly(&out, false);
            }
            assert_eq!(
                after.as_deref(),
                Some(before.as_slice()),
                "{name}: the existing output was lost or changed (exit {code:?})\nstdout:\n{stdout}\nstderr:\n{stderr}"
            );
            assert_eq!(
                code,
                Some(1),
                "{name}: stdout:\n{stdout}\nstderr:\n{stderr}"
            );
            assert!(
                stderr.contains(name) && stderr.contains("cannot write"),
                "{name}: the failure does not name the output:\n{stderr}"
            );
        }
        // Writable again: the build replaces the file whole.
        let (code, stdout, stderr) = build(&src, &out);
        assert_eq!(
            code,
            Some(0),
            "{name}: stdout:\n{stdout}\nstderr:\n{stderr}"
        );
        let written = std::fs::read(&out).expect("read output");
        assert_ne!(written, before, "{name}: the output was not replaced");
        let head: &[u8] = if name.ends_with(".step") {
            b"ISO-10303-21"
        } else {
            b"solid"
        };
        assert!(written.starts_with(head), "{name}: not a fresh export");
    }
    // No temporary file or directory is left next to the outputs.
    assert_eq!(
        files_in(&dir),
        ["layout.datum", "layout.step", "layout.stl"]
    );
    let _ = std::fs::remove_dir_all(&dir);
}
