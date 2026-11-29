//! A failed STEP / STL write never loses the file already at the destination: every
//! kernel writer writes a sibling temporary file and moves it over the destination only
//! after the write succeeded (`datum-occt/src/lib.rs`, `write_atomically`).

use datum_core::geom::{AssemblyStepItem, GeometryBackend, Handle};
use datum_core::step_names::NamedNode;
use datum_occt::OcctBackend;
use std::path::{Path, PathBuf};

/// A fresh, process-unique scratch directory (pid + counter); removed by the caller.
fn scratch(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "datum_write_keeps_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create scratch dir");
    dir
}

fn set_readonly(path: &Path, ro: bool) {
    let mut perm = std::fs::metadata(path).expect("stat").permissions();
    perm.set_readonly(ro);
    std::fs::set_permissions(path, perm).expect("chmod");
}

/// Two separate boxes in one compound (a union deliverable's shape).
fn two_boxes(b: &mut OcctBackend) -> (Handle, Handle, Handle) {
    let a = b.box3(10.0, 10.0, 10.0).expect("box");
    let c = b.box3(10.0, 10.0, 10.0).expect("box");
    let c = b.translate(c, 30.0, 0.0, 0.0).expect("move");
    let both = b.compound(&[a, c]).expect("compound");
    (a, c, both)
}

/// The writers under test, each writing `both` (or its members) to the given path.
fn writers() -> Vec<(&'static str, &'static str)> {
    vec![
        ("step", "step"),
        ("step_named", "step"),
        ("step_assembly", "step"),
        ("stl", "stl"),
    ]
}

fn write(b: &mut OcctBackend, which: &str, path: &Path) -> Result<(), String> {
    let (a, c, both) = two_boxes(b);
    let r = match which {
        "step" => b.write_step(both, path),
        "step_named" => {
            let tree = NamedNode {
                name: "pair".into(),
                children: vec![
                    NamedNode {
                        name: "left".into(),
                        children: vec![],
                    },
                    NamedNode {
                        name: "right".into(),
                        children: vec![],
                    },
                ],
            };
            b.write_step_named(both, &tree, path)
        }
        "step_assembly" => {
            let items = [
                AssemblyStepItem {
                    handle: a,
                    name: "left".into(),
                    rgb: [1.0, 0.0, 0.0],
                },
                AssemblyStepItem {
                    handle: c,
                    name: "right".into(),
                    rgb: [0.0, 0.0, 1.0],
                },
            ];
            b.write_step_assembly(&items, "pair", path)
        }
        "stl" => b.write_stl(both, path, 0.1).map(|_| ()),
        other => panic!("unknown writer {other}"),
    };
    r.map_err(|e| e.to_string())
}

/// Running as root ignores the read-only bit: the precondition of the read-only test.
fn readonly_is_enforced(dir: &Path) -> bool {
    let probe = dir.join("probe");
    std::fs::write(&probe, b"x").expect("probe");
    set_readonly(&probe, true);
    let enforced = std::fs::OpenOptions::new()
        .write(true)
        .open(&probe)
        .is_err();
    set_readonly(&probe, false);
    let _ = std::fs::remove_file(&probe);
    enforced
}

// Value: protects=a failed `build -o` / export write never deletes the user's existing output; fails_when=a writer removes its destination after a failed open (the shim's `std::remove(path)` cleanup unlinked a read-only destination in a writable directory); why_new=no test wrote over an existing file the kernel could not open; seam=none; no_claim=a destination the user can delete themselves (a read-only DIRECTORY is not tested).
#[test]
fn a_read_only_destination_survives_every_writer() {
    let dir = scratch("readonly");
    if !readonly_is_enforced(&dir) {
        eprintln!("skipped: the read-only bit is not enforced for this user (root)");
        let _ = std::fs::remove_dir_all(&dir);
        return;
    }
    let mut b = OcctBackend::new();
    for (which, ext) in writers() {
        let dest = dir.join(format!("{which}.{ext}"));
        let before = format!("the user's own {which} file\n").into_bytes();
        std::fs::write(&dest, &before).expect("seed destination");
        set_readonly(&dest, true);
        let r = write(&mut b, which, &dest);
        let after = std::fs::read(&dest);
        if dest.exists() {
            set_readonly(&dest, false);
        }
        assert!(
            r.is_err(),
            "{which}: writing over a read-only file succeeded"
        );
        assert_eq!(
            after.ok().as_deref(),
            Some(before.as_slice()),
            "{which}: the read-only destination was lost or changed by a failed write ({r:?})"
        );
    }
    // Nothing but the four destinations is left behind (no temporary file).
    let mut left: Vec<String> = std::fs::read_dir(&dir)
        .expect("read dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    left.sort();
    assert_eq!(
        left,
        [
            "step.step",
            "step_assembly.step",
            "step_named.step",
            "stl.stl"
        ],
        "a failed write left a temporary file behind"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// `bytes` with the NEXT_ASSEMBLY_USAGE_OCCURRENCE ids blanked: OCCT numbers them from a
/// PROCESS-wide counter, so the second named STEP written in one process carries other ids
/// than the first (as it did before the temporary-file write); everything else must match.
fn without_nauo_ids(bytes: &[u8]) -> Vec<u8> {
    let text = String::from_utf8_lossy(bytes);
    let mut out = String::with_capacity(text.len());
    for line in text.lines() {
        match line.find("NEXT_ASSEMBLY_USAGE_OCCURRENCE('") {
            Some(at) => {
                let head = at + "NEXT_ASSEMBLY_USAGE_OCCURRENCE('".len();
                let tail = line[head..].find('\'').map_or(line.len(), |q| head + q);
                out.push_str(&line[..head]);
                out.push('#');
                out.push_str(&line[tail..]);
            }
            None => out.push_str(line),
        }
        out.push('\n');
    }
    out.into_bytes()
}

// Value: protects=a successful write replaces an existing writable destination with the bytes a fresh write produces (the temporary file carries the destination's NAME, which the STEP header and products are named after) and leaves no temporary behind; fails_when=the temporary-file write changes the bytes (a STEP named after the temporary file), keeps the stale file, or leaves the temporary behind; why_new=the temp-and-rename write is new; seam=none; no_claim=the NAUO ids (a process-wide OCCT counter) or byte identity across OCCT versions.
#[test]
fn a_successful_write_replaces_the_destination_with_a_fresh_writes_bytes() {
    let dir = scratch("replace");
    let mut b = OcctBackend::new();
    for (which, ext) in writers() {
        let dest = dir.join(format!("part_{which}.{ext}"));
        write(&mut b, which, &dest).expect("fresh write");
        let want = std::fs::read(&dest).expect("read fresh");
        std::fs::remove_file(&dest).expect("remove fresh");
        // The same name again, now over an existing file.
        std::fs::write(&dest, b"stale").expect("seed destination");
        write(&mut b, which, &dest).expect("write over an existing file");
        let got = std::fs::read(&dest).expect("read replaced");
        assert!(
            without_nauo_ids(&got) == without_nauo_ids(&want),
            "{which}: the replaced file differs from a fresh write"
        );
        // The part STEPs are named after their file (the assembly after its top product).
        if which == "step" || which == "step_named" {
            let text = String::from_utf8_lossy(&got);
            assert!(
                text.contains(&format!("FILE_NAME('part_{which}.step'")),
                "{which}: the STEP header does not name the destination"
            );
        }
        std::fs::remove_file(&dest).expect("remove");
    }
    let left: Vec<_> = std::fs::read_dir(&dir).expect("read dir").collect();
    assert!(
        left.is_empty(),
        "a write left a temporary file behind: {left:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
