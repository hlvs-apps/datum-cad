//! A failed STEP / STL write never loses the file already at the destination, and a
//! successful one never widens who may read it: every kernel writer stages its file first
//! and then either renames it over the destination with the destination's owner, mode and
//! extended attributes (its ACL), or overwrites the destination in place — a hard-linked
//! file, a read-only directory (`datum-occt/src/lib.rs`, `write_atomically`: the replace
//! policy).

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

/// What a fresh write of `which` to a file named `name` produces (NAUO ids blanked).
fn fresh_bytes(b: &mut OcctBackend, which: &str, name: &str) -> Vec<u8> {
    let dir = scratch("fresh");
    let path = dir.join(name);
    write(b, which, &path).expect("fresh write");
    let bytes = std::fs::read(&path).expect("read fresh");
    let _ = std::fs::remove_dir_all(&dir);
    without_nauo_ids(&bytes)
}

/// `got` (NAUO ids blanked) is `want` — a short failure message, never two byte dumps.
fn same_bytes(got: &[u8], want: &[u8], what: &str) {
    let got = without_nauo_ids(got);
    assert!(
        got == want,
        "{what} ({} bytes, a fresh write has {}; starts {:?})",
        got.len(),
        want.len(),
        String::from_utf8_lossy(&got[..got.len().min(40)])
    );
}

/// The `.datum-write-*` staging directories left in `dir`.
fn leftovers(dir: &Path) -> Vec<String> {
    std::fs::read_dir(dir)
        .expect("read dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.starts_with(".datum-write-"))
        .collect()
}

#[cfg(unix)]
fn mode_of(path: &Path) -> u32 {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(path).expect("stat").permissions().mode() & 0o7777
}

#[cfg(unix)]
fn chmod(path: &Path, mode: u32) {
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(mode)).expect("chmod");
}

/// `getfacl` of `path` (numeric ids, no header), or why it could not be read.
#[cfg(unix)]
fn acl_of(path: &Path) -> Result<String, String> {
    let out = std::process::Command::new("getfacl")
        .args(["--omit-header", "--numeric", "--absolute-names"])
        .arg(path)
        .output()
        .map_err(|e| format!("getfacl: {e}"))?;
    if !out.status.success() {
        return Err(String::from_utf8_lossy(&out.stderr).into_owned());
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

/// `setfacl <args> <path>`, or why it failed (no tool, a filesystem without ACLs).
#[cfg(unix)]
fn setfacl(args: &[&str], path: &Path) -> Result<(), String> {
    let out = std::process::Command::new("setfacl")
        .args(args)
        .arg(path)
        .output()
        .map_err(|e| format!("setfacl: {e}"))?;
    if !out.status.success() {
        return Err(String::from_utf8_lossy(&out.stderr).into_owned());
    }
    Ok(())
}

// Value: protects=replacing an export never widens who may read it: a destination's POSIX ACL survives every writer (a 0640 file that grants a named reviewer read and denies its owning group — the same mode on a new inode without the ACL lets the group read), and a replacement never picks up an ACL the destination did not have (a directory's default ACL inherited by the staged file); fails_when=the writer renames a new inode over the destination carrying only the mode bits, or keeps the staged file's inherited ACL; why_new=the earlier write tests compared bytes only; seam=none; no_claim=access through a changed owner (setting that up needs root), filesystems without ACLs (skipped with a printed note).
#[cfg(unix)]
#[test]
fn a_destinations_acl_survives_every_writer_and_none_is_added() {
    let dir = scratch("acl");
    let mut b = OcctBackend::new();
    // The finding's ACL: the owner reads and writes, a named user (65534, `nobody`) reads,
    // the owning group has NO access — and the mode still reads 0640 (the group bits show
    // the mask).
    let acl = "u:65534:r,g::-,m::r";
    let probe = dir.join("probe");
    std::fs::write(&probe, b"x").expect("probe");
    if let Err(e) = setfacl(&["-m", acl], &probe) {
        eprintln!(
            "SKIPPED a_destinations_acl_survives_every_writer_and_none_is_added: no POSIX ACLs \
             in {} ({})",
            dir.display(),
            e.trim()
        );
        let _ = std::fs::remove_dir_all(&dir);
        return;
    }
    let _ = std::fs::remove_file(&probe);
    for (which, ext) in writers() {
        let dest = dir.join(format!("{which}.{ext}"));
        std::fs::write(&dest, b"the reviewed model\n").expect("seed destination");
        chmod(&dest, 0o640);
        setfacl(&["-m", acl], &dest).expect("setfacl");
        let before = acl_of(&dest).expect("getfacl");
        assert!(before.contains("user:65534:r--"), "{before}");
        write(&mut b, which, &dest).expect("write over the ACL-protected file");
        let after = acl_of(&dest).expect("getfacl");
        assert_eq!(after, before, "{which}: the destination's ACL changed");
        assert_eq!(
            mode_of(&dest),
            0o640,
            "{which}: the destination's mode changed"
        );
        same_bytes(
            &std::fs::read(&dest).expect("read"),
            &fresh_bytes(&mut b, which, &format!("{which}.{ext}")),
            &format!("{which}: the destination does not hold the new bytes"),
        );
    }
    // A directory whose DEFAULT ACL grants `nobody` read-write: a file created in it — the
    // staged file too — inherits that entry. The destination had it removed.
    let sub = dir.join("shared");
    std::fs::create_dir(&sub).expect("subdir");
    setfacl(&["-d", "-m", "u:65534:rw"], &sub).expect("default ACL");
    for (which, ext) in writers() {
        let dest = sub.join(format!("{which}.{ext}"));
        std::fs::write(&dest, b"private\n").expect("seed destination");
        setfacl(&["-b"], &dest).expect("strip the inherited ACL");
        chmod(&dest, 0o600);
        let before = acl_of(&dest).expect("getfacl");
        assert!(!before.contains("65534"), "{before}");
        write(&mut b, which, &dest).expect("write over the private file");
        let after = acl_of(&dest).expect("getfacl");
        assert_eq!(
            after, before,
            "{which}: the replacement gained an inherited ACL"
        );
        assert_eq!(
            mode_of(&dest),
            0o600,
            "{which}: the destination's mode changed"
        );
    }
    assert!(leftovers(&dir).is_empty() && leftovers(&sub).is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=an existing, writable export in a directory this user cannot write is still overwritten (as a direct write did) with the new bytes, and nothing is left behind; fails_when=the writer insists on a temporary file next to the destination and refuses the write; why_new=the temp-and-rename write needs a writable directory; seam=none; no_claim=a NEW file in a read-only directory (refused, as any write is).
#[cfg(unix)]
#[test]
fn a_writable_file_in_a_read_only_directory_is_overwritten() {
    let dir = scratch("rodir");
    let mut b = OcctBackend::new();
    for (which, ext) in writers() {
        std::fs::write(dir.join(format!("{which}.{ext}")), b"stale").expect("seed");
    }
    chmod(&dir, 0o555);
    let mut results = Vec::new();
    for (which, ext) in writers() {
        let dest = dir.join(format!("{which}.{ext}"));
        let r = write(&mut b, which, &dest);
        let got = std::fs::read(&dest);
        results.push((which, ext, r, got));
    }
    let left = leftovers(&dir);
    chmod(&dir, 0o755);
    for (which, ext, r, got) in results {
        r.unwrap_or_else(|e| panic!("{which}: writing a writable file in a read-only dir: {e}"));
        same_bytes(
            &got.expect("read"),
            &fresh_bytes(&mut b, which, &format!("{which}.{ext}")),
            &format!("{which}: the file does not hold the new bytes"),
        );
    }
    assert!(
        left.is_empty(),
        "a staging directory was left behind: {left:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a write through a symlink keeps the link and writes its target — also through a DANGLING link, whose target is created; fails_when=the link is replaced by a regular file, or a dangling link fails to resolve (canonicalize) and the write is refused; why_new=no test wrote through a symlink; seam=none; no_claim=a link into a missing directory (refused: no directory is created).
#[cfg(unix)]
#[test]
fn a_symlinked_destination_keeps_the_link_and_writes_its_target() {
    let dir = scratch("symlink");
    let mut b = OcctBackend::new();
    std::fs::create_dir(dir.join("real")).expect("subdir");
    for (which, ext) in writers() {
        for dangling in [false, true] {
            let target_name = format!("{which}-{dangling}.{ext}");
            let target = dir.join("real").join(&target_name);
            let link_name = format!("link-{which}-{dangling}.{ext}");
            let link = dir.join(&link_name);
            if !dangling {
                std::fs::write(&target, b"stale").expect("seed target");
            }
            // A RELATIVE link, resolved against the link's own directory.
            std::os::unix::fs::symlink(Path::new("real").join(&target_name), &link)
                .expect("symlink");
            write(&mut b, which, &link)
                .unwrap_or_else(|e| panic!("{which} (dangling {dangling}): {e}"));
            let is_link = std::fs::symlink_metadata(&link)
                .expect("lstat")
                .file_type()
                .is_symlink();
            assert!(
                is_link,
                "{which} (dangling {dangling}): the link became a file"
            );
            let got = std::fs::read(&target).expect("the target was written");
            // Named after the path the write was asked for (a direct write's header).
            same_bytes(
                &got,
                &fresh_bytes(&mut b, which, &link_name),
                &format!("{which} (dangling {dangling}): the target does not hold the new bytes"),
            );
        }
    }
    assert!(leftovers(&dir).is_empty() && leftovers(&dir.join("real")).is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a destination with a second hard link is overwritten in place, so both names show the new bytes (what a plain write does) and the link count stays; fails_when=a new inode is renamed over one name, splitting the pair (the other name keeps the stale file); why_new=no test wrote a hard-linked file; seam=none; no_claim=none.
#[cfg(unix)]
#[test]
fn a_hard_linked_destination_stays_linked() {
    use std::os::unix::fs::MetadataExt;
    let dir = scratch("hardlink");
    let mut b = OcctBackend::new();
    // A short old file (the new one is longer) and a long one (it must be cut).
    for (n, seed) in [b"stale".to_vec(), vec![b'x'; 1 << 20]]
        .into_iter()
        .enumerate()
    {
        for (which, ext) in writers() {
            let name = format!("{which}-{n}.{ext}");
            let dest = dir.join(&name);
            let other = dir.join(format!("{which}-{n}-other.{ext}"));
            std::fs::write(&dest, &seed).expect("seed");
            std::fs::hard_link(&dest, &other).expect("hard link");
            write(&mut b, which, &dest).unwrap_or_else(|e| panic!("{which}: {e}"));
            let want = fresh_bytes(&mut b, which, &name);
            same_bytes(&std::fs::read(&dest).expect("read"), &want, which);
            same_bytes(
                &std::fs::read(&other).expect("read"),
                &want,
                &format!("{which}: the second hard link kept the old bytes"),
            );
            assert_eq!(std::fs::metadata(&dest).expect("stat").nlink(), 2);
        }
    }
    assert!(leftovers(&dir).is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}
