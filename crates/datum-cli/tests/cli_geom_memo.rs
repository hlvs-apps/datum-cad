//! The P2 backend geometry memo through the real CLI (plan W3 perf bullet P2, Outside
//! Voice OV7): `datum export` / `datum build -o` on the many-identical-parts fixture
//! (`crates/datum-occt/tests/fixtures/link_chain.datum`, 128 glued links) write the SAME
//! files, byte for byte, with the memo on (the default) and off (`DATUM_GEOM_MEMO=off`) —
//! and the per-part export still writes all 128 parts under the existing names (nothing
//! merged). And although the links share one kernel build, a face of link 57 still names link
//! 57's construction (`datum_core::geom::face_origins`). Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn fixture() -> String {
    format!(
        "{}/../datum-occt/tests/fixtures/link_chain.datum",
        env!("CARGO_MANIFEST_DIR")
    )
}

/// A process-unique scratch path in the system temp dir.
fn unique_tmp(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "datum_cli_geom_memo_{stem}_{}_{n}",
        std::process::id()
    ))
}

/// Run `datum <args...>` with the memo on or off: (exit code, stdout, stderr).
fn run(memo: bool, args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("DATUM_GEOM_MEMO", if memo { "on" } else { "off" })
        // Both modes must really compute (never a gate verdict cached by another test).
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `(file name, bytes)` of every file in `dir`, sorted by name.
fn files(dir: &Path) -> Vec<(String, Vec<u8>)> {
    let mut v: Vec<(String, Vec<u8>)> = std::fs::read_dir(dir)
        .expect("read the export dir")
        .map(|e| {
            let e = e.expect("dir entry");
            (
                e.file_name().to_string_lossy().into_owned(),
                std::fs::read(e.path()).expect("read an exported file"),
            )
        })
        .collect();
    v.sort();
    v
}

#[test]
fn export_writes_the_same_128_parts_with_and_without_the_memo() {
    let src = fixture();
    let mut outputs = Vec::new();
    for memo in [false, true] {
        let dir = unique_tmp(if memo { "on" } else { "off" });
        let (code, stdout, stderr) =
            run(memo, &["export", &src, "-o", dir.to_str().expect("utf-8")]);
        assert_eq!(
            code,
            Some(0),
            "memo {memo}: stdout:\n{stdout}\nstderr:\n{stderr}"
        );
        // The output directory is the only thing that differs between the two runs.
        let stdout = stdout.replace(dir.to_str().expect("utf-8"), "<DIR>");
        outputs.push((files(&dir), stdout, stderr));
        let _ = std::fs::remove_dir_all(&dir);
    }
    let (off, on) = (&outputs[0], &outputs[1]);
    // OV7: 128 links are 128 parts (one STEP + one STL each), under the existing names, plus
    // the deliverable's one 3MF of its printed parts (byte-compared below as well).
    assert_eq!(on.0.len(), 257);
    assert_eq!(on.0.iter().filter(|(n, _)| n.ends_with(".3mf")).count(), 1);
    for k in 0..128 {
        for ext in ["step", "stl"] {
            let name = format!("part-{k}.{ext}");
            assert!(on.0.iter().any(|(n, _)| *n == name), "{name} written");
        }
    }
    assert!(on.1.contains("part `part-127`"), "{}", on.1);
    let names = |v: &[(String, Vec<u8>)]| v.iter().map(|(n, _)| n.clone()).collect::<Vec<_>>();
    assert_eq!(names(&on.0), names(&off.0));
    for ((name, a), (_, b)) in on.0.iter().zip(off.0.iter()) {
        assert!(a == b, "{name}: the memo changed the exported bytes");
    }
    assert_eq!(on.1, off.1, "the same report");
    assert_eq!(on.2, off.2);
}

#[test]
fn build_writes_the_same_assembled_step_with_and_without_the_memo() {
    let src = fixture();
    let mut outputs = Vec::new();
    for memo in [false, true] {
        let dir = unique_tmp(if memo { "build_on" } else { "build_off" });
        std::fs::create_dir_all(&dir).expect("mk dir");
        // The same file NAME in both runs: it is pinned into the STEP header.
        let out = dir.join("chain.step");
        let (code, stdout, stderr) =
            run(memo, &["build", &src, "-o", out.to_str().expect("utf-8")]);
        assert_eq!(
            code,
            Some(0),
            "memo {memo}: stdout:\n{stdout}\nstderr:\n{stderr}"
        );
        outputs.push(std::fs::read(&out).expect("read the STEP"));
        let _ = std::fs::remove_dir_all(&dir);
    }
    assert!(outputs[0].starts_with(b"ISO-10303-21"));
    assert!(
        outputs[0] == outputs[1],
        "the memo changed the assembled STEP bytes"
    );
}

// Value: protects=memo instances keep their own ShapeIds: a click on link 57 names link 57;
// fails_when=the origins of the kept copy (link 0's) are handed out with it; why_new=the tests
// above compare bytes only; seam=none; no_claim=the lowering workers (datum-occt
// tests/face_origins.rs)
#[test]
fn each_link_names_its_own_construction_with_and_without_the_memo() {
    use datum_core::geom::{face_origins, lower_with_placements, GeometryBackend};
    use datum_core::ir::ShapeId;
    let design = datum_core::pipeline::compile_path(Path::new(&fixture()))
        .design
        .expect("the fixture compiles");
    /// The shapes `root` is built from, itself included.
    fn tree(design: &datum_core::ir::Design, root: ShapeId) -> std::collections::BTreeSet<ShapeId> {
        let mut seen = std::collections::BTreeSet::new();
        let mut open = vec![root];
        while let Some(id) = open.pop() {
            if seen.insert(id) {
                open.extend(design.shapes[id.0].inputs.iter().copied());
            }
        }
        seen
    }
    let mut answers = Vec::new();
    for memo in [false, true] {
        let mut b = datum_occt::OcctBackend::new();
        b.set_geom_cache_dir(None);
        b.set_parallel_lowering(false);
        b.set_geom_memo(memo);
        let (whole, placed) = lower_with_placements(&design, &mut b).expect("lowers");
        assert_eq!(b.geom_memo_stats().hits > 0, memo);
        let links = &placed[..128];
        let mut of_links = Vec::new();
        for &(link, h) in links {
            let origins = face_origins(&design, &mut b, link, h).expect("origins");
            let own = tree(&design, link);
            for o in &origins {
                assert!(o.exact && o.path.iter().all(|s| own.contains(&s.shape)));
            }
            of_links.push(origins);
        }
        // The same faces asked through the whole chain: below the chain's step, link by link.
        let (root, _) = *placed.last().expect("the chain");
        let through = face_origins(&design, &mut b, root, whole).expect("origins");
        let below: Vec<_> = through.iter().map(|o| &o.path[1..]).collect();
        let each: Vec<_> = of_links.iter().flatten().map(|o| &o.path[..]).collect();
        assert_eq!(below, each);
        assert_eq!(b.face_count(whole).expect("faces"), each.len());
        // Link 57's walls are link 57's; link 0 has the same ones, and none of them.
        let nodes = |k: usize| -> std::collections::BTreeSet<ShapeId> {
            let links: &Vec<_> = &of_links[k];
            links.iter().filter_map(|o| o.node()).collect()
        };
        assert_eq!(nodes(57).len(), nodes(0).len());
        assert!(nodes(57).len() >= 5, "plate, rounding, two holes, slot");
        assert!(nodes(57).is_disjoint(&nodes(0)));
        answers.push((of_links, through));
    }
    assert!(answers[0] == answers[1], "the memo changed an origin");
}

// Value: protects=a font file that is replaced under its name gives the part with the new letters,
// with the geometry cache on: the bytes of a build without one; fails_when=the cache knows a text by
// its words or its font's name, and serves the old letters; why_new=no other test replaces a font
// between two builds that share a cache; seam=DATUM_GEOM_CACHE; no_claim=the viewer, whose sources
// cli_display.rs tests
#[test]
fn a_replaced_font_gives_a_new_step_with_the_geometry_cache_on() {
    let dir = unique_tmp("font");
    std::fs::create_dir_all(&dir).expect("mk dir");
    let fonts = Path::new(env!("CARGO_MANIFEST_DIR")).join("../datum-core/tests/fixtures/fonts");
    let source = dir.join("label.datum");
    std::fs::write(
        &source,
        "import_font brand \"brand.ttf\";
         fn main() {
             process fdm;
             let mark = extrude(text_profile(\"ŧä fi gB\", 6mm, font: brand), 1mm, datum_z());
             emit cut(box(50mm, 14mm, 3mm), move(mark, 25mm, 7mm, 2.4mm));
         }",
    )
    .expect("write the source");
    let cache = dir.join("cache");
    let built = |cache: &std::ffi::OsStr| {
        let out = dir.join("label.step");
        let run = Command::new(env!("CARGO_BIN_EXE_datum"))
            .arg("build")
            .args([&source, Path::new("-o"), &out])
            .env("DATUM_GEOM_CACHE", cache)
            .env("DATUM_GATE_CACHE", "off")
            .output()
            .expect("run datum");
        let said = String::from_utf8_lossy(&run.stderr);
        assert_eq!(run.status.code(), Some(0), "{said}");
        std::fs::read(&out).expect("read the STEP")
    };
    let mut steps = Vec::new();
    for font in ["NotoSans-subset.ttf", "NotoSans-subset.otf"] {
        std::fs::copy(fonts.join(font), dir.join("brand.ttf")).expect("a font");
        let first = built(cache.as_os_str());
        assert!(first == built(cache.as_os_str()), "{font}: from the cache");
        assert!(first == built("off".as_ref()), "{font}: without a cache");
        steps.push(first);
    }
    assert!(steps[0] != steps[1], "the letters of the old font");
    // The cache did hold the letters, or it had nothing to get wrong.
    let entries = cache.join(datum_occt::GEOM_CACHE_ENTRY_DIR);
    let entries = std::fs::read_dir(entries).expect("a cache").count();
    assert!(entries >= 2, "{entries} shapes kept");
    let _ = std::fs::remove_dir_all(&dir);
}
