//! The VERDICT CACHE (`DATUM_GATE_CACHE`, `src/verdict_cache.rs`) and STEP files that load
//! ANOTHER file. A verdict is keyed on the bytes of every imported asset; a STEP assembly whose
//! component is an external reference makes OpenCASCADE read the referenced file too, and no key
//! holds its bytes — so the cache stands down for the run. OCCT 7.9 follows such a reference
//! through a `DOCUMENT_FILE` (short `DCMFL`) or a `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS`
//! (short `PDWAD`) naming a plain `DOCUMENT`; each form is written here, the referenced part
//! grown into a collision between two cached runs, and the second run must report what a fresh
//! run reports. Requires the default `occt` feature. Each `datum` run is its own process.

use std::path::{Path, PathBuf};
use std::process::Command;

mod external_step;
use external_step::{assembly_step, write_part};

fn tmp(stem: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "cli_verdict_cache_external_refs_{stem}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create the test dir");
    dir
}

/// One run: exit code, stdout, stderr without the profile lines, and the profile lines.
#[derive(Debug)]
struct Run {
    code: Option<i32>,
    stdout: String,
    stderr: String,
    profile: String,
}

impl Run {
    fn cache_lines(&self, what: &str) -> usize {
        self.profile
            .lines()
            .filter(|l| l.contains("] verdict cache: ") && l.contains(what))
            .count()
    }
}

/// `datum <args>` in `dir` with the verdict cache at `cache` (`None`: `off`), the profile on (it
/// says what the cache did), the geometry cache off (the user's is never filled) and every
/// switch the key reads cleared.
fn datum(dir: &Path, args: &[&str], cache: Option<&Path>) -> Run {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args)
        .current_dir(dir)
        .env("DATUM_ASSEMBLY_PROFILE", "1")
        .env("DATUM_GEOM_CACHE", "off");
    for v in [
        "DATUM_MESH_DEBUG",
        "DATUM_INSERTION_DEBUG",
        "DATUM_JOINT_PROFILE",
        "DATUM_MOTION_PROFILE",
        "DATUM_INFER_DEBUG",
        "DATUM_GEOM_MEMO",
        "DATUM_MESH_COLLISION",
        "DATUM_LOWERING_MEMO",
        "DATUM_CONCURRENT_PHASES",
        "DATUM_ASSEMBLY_LANES",
        "DATUM_SHARED_MESHES",
    ] {
        c.env_remove(v);
    }
    match cache {
        Some(dir) => c.env("DATUM_GATE_CACHE", dir),
        None => c.env("DATUM_GATE_CACHE", "off"),
    };
    let out = c.output().expect("run datum");
    let stderr = String::from_utf8_lossy(&out.stderr);
    let (profile, rest): (Vec<&str>, Vec<&str>) = stderr
        .split_inclusive('\n')
        .partition(|l| l.starts_with("[assembly-profile]"));
    Run {
        code: out.status.code(),
        stdout: String::from_utf8_lossy(&out.stdout).into_owned(),
        stderr: rest.concat(),
        profile: profile.concat(),
    }
}

/// A cached `datum assembly` on a STEP assembly whose component loads `extpart.stp` through
/// `form`: the referenced part changes between two cached runs (the assembly file does not),
/// and each cached run reports exactly what a fresh run (cache off) reports, the cache standing
/// down for the run. The fresh runs must differ — the kernel follows the reference — or the
/// check would pass vacuously.
fn a_changed_referenced_file_is_never_stale(form: &str) {
    let dir = tmp(form);
    let cache = dir.join("cache");
    std::fs::write(dir.join("main.stp"), assembly_step(form)).expect("write the assembly");
    let design = dir.join("pick.datum");
    std::fs::write(
        &design,
        "import_geometry g \"main.stp#asm\";\n\
         fn main() {\n    process fdm;\n    \
         let block = move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm);\n    \
         let u = union(g, block);\n    emit u;\n}\n",
    )
    .expect("write the design");
    let design = design.to_string_lossy().into_owned();
    let args = ["assembly", design.as_str()];

    // The referenced part 10 mm long (x 1..11 mm): clear of the block (x 20..25 mm).
    write_part(&dir, 10);
    let fresh_clear = datum(&dir, &args, None);
    let warm_cache = datum(&dir, &args, Some(&cache));
    // Grown to 30 mm (x 1..31 mm): it collides with the block. main.stp is unchanged.
    write_part(&dir, 30);
    let fresh_collides = datum(&dir, &args, None);
    let after = datum(&dir, &args, Some(&cache));

    assert!(
        fresh_collides.stdout.contains("parts collide")
            && !fresh_clear.stdout.contains("parts collide"),
        "{form}: OCCT follows the reference (the grown part collides)\nclear: {}\ngrown: {}",
        fresh_clear.stdout,
        fresh_collides.stdout
    );
    assert_eq!(
        (&after.code, &after.stdout, &after.stderr),
        (
            &fresh_collides.code,
            &fresh_collides.stdout,
            &fresh_collides.stderr
        ),
        "{form}: the cached run after the referenced file changed reports what a fresh run \
         reports\nprofile: {}",
        after.profile
    );
    assert_eq!(
        (&warm_cache.code, &warm_cache.stdout, &warm_cache.stderr),
        (&fresh_clear.code, &fresh_clear.stdout, &fresh_clear.stderr),
        "{form}: the first cached run reports what a fresh run reports"
    );
    for run in [&warm_cache, &after] {
        assert!(
            run.cache_lines("off for this run") >= 1
                && run.profile.contains("references other files"),
            "{form}: the cache stands down for the run\n{}",
            run.profile
        );
        assert_eq!(
            (
                run.cache_lines(" stored ("),
                run.cache_lines(" reused (key ")
            ),
            (0, 0),
            "{form}: nothing stored or reused\n{}",
            run.profile
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a cached assembly on a STEP file referencing another through a
// DOCUMENT_FILE (what OpenCASCADE writes) reports the referenced file's change; fails_when=the
// asset key holds only the assembly file's bytes and the cache does not stand down (the warm
// run replays the stale PASS over a collision); why_new=the scan's keyword set grew;
// seam=none; no_claim=references inside the referenced file (never read unless the main file
// names one).
#[test]
fn a_document_file_reference_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("document_file");
}

// Value: protects=the reviewer's end-to-end case: the file OpenCASCADE writes, its
// DOCUMENT_FILE keyword spelled with the AP214 short name DCMFL; fails_when=only
// DOCUMENT_FILE is scanned (the warm run reused `assembly `u`` and printed PASS where a fresh
// run reports 125 mm³ of collision); why_new=review finding p1/outside-voice#3; seam=none;
// no_claim=references inside the referenced file.
#[test]
fn the_reviewers_dcmfl_reference_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("occt_dcmfl");
}

// Value: protects=a document reference straight to a DCMFL file, no product definition with
// associated documents anywhere, stands the cache down; fails_when=DCMFL is not scanned (no
// other keyword is in this file, unlike the OCCT-written one); why_new=review finding
// p1/outside-voice#3; seam=none; no_claim=references inside the referenced file.
#[test]
fn a_dcmfl_reference_alone_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("dcmfl");
}

// Value: protects=an AP203 reference — the component's product definition WITH ASSOCIATED
// DOCUMENTS naming a plain DOCUMENT, no document file anywhere — stands the cache down;
// fails_when=only document-file keywords are scanned; why_new=review finding
// p1/outside-voice#3; seam=none; no_claim=references inside the referenced file.
#[test]
fn a_product_definition_with_associated_documents_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("pdwad_long");
}

// Value: protects=the same reference through the short name PDWAD stands the cache down;
// fails_when=only the long keyword is scanned; why_new=review finding p1/outside-voice#3;
// seam=none; no_claim=references inside the referenced file.
#[test]
fn a_pdwad_reference_never_replays_a_stale_verdict() {
    a_changed_referenced_file_is_never_stale("pdwad_short");
}
