//! The persistent geometry cache and imported files: a part built on an `import_geometry` is
//! read back as long as the file's CONTENT is the same, wherever the file is, and is built
//! again as soon as one byte of it changes. Either way the lowering gives what a build without
//! a cache gives: the same exact B-rep, warnings, face origins and obligation verdicts.

use std::path::{Path, PathBuf};
use std::time::Duration;

use datum_core::discharge::discharge;
use datum_core::geom::{
    face_origins, lower_with_placements_with_warnings, AssemblyStepItem, GeometryBackend,
};
use datum_core::ir::Design;
use datum_core::pipeline::compile_path;
use datum_occt::{GeomCacheStats, OcctBackend};

/// A project directory with `main.datum` = `source`; the files its imports name are written
/// beside it first.
fn project(files: &[(&str, &[u8])], source: &str) -> (tempfile::TempDir, Design) {
    let dir = tempfile::tempdir().expect("tempdir");
    for (name, bytes) in files {
        let path = dir.path().join(name);
        std::fs::create_dir_all(path.parent().expect("parent")).expect("dirs");
        std::fs::write(path, bytes).expect("write");
    }
    let design = compiled(dir.path(), source);
    (dir, design)
}

fn compiled(dir: &Path, source: &str) -> Design {
    let main = dir.join("main.datum");
    std::fs::write(&main, source).expect("write");
    let r = compile_path(&main);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    r.design.expect("a design")
}

/// The STEP (or STL) file of a `d` x `d` x 8 mm block with a 6 mm bore.
fn part_file(d: f64, ext: &str) -> Vec<u8> {
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join(format!("part.{ext}"));
    let mut b = OcctBackend::new();
    let block = b.box3(d, d, 8.0).expect("box");
    let bore = b.cylinder(6.0, 20.0).expect("cylinder");
    let bore = b
        .translate(bore, d / 2.0, d / 2.0, -5.0)
        .expect("translate");
    let part = b.cut(block, bore).expect("cut");
    if ext == "stl" {
        b.write_stl(part, &path, 0.1).expect("stl");
    } else {
        b.write_step(part, &path).expect("step");
    }
    std::fs::read(&path).expect("read")
}

/// `examples/vendor/plug.step`: a 12 x 18 mm cylinder.
fn plug() -> Vec<u8> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/vendor/plug.step");
    std::fs::read(path).expect("plug.step")
}

/// Everything a consumer of the lowering reads, as text (floats by their bits). A group of
/// solids is compared by its STEP file: two parts that were built from one shared shape are two
/// separate shapes when they are read back, which the group's B-rep shows and no file does.
fn lowered(design: &Design, cache: Option<&Path>) -> (String, GeomCacheStats) {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(cache.map(PathBuf::from));
    b.set_geom_cache_min_build(Duration::ZERO);
    let l = lower_with_placements_with_warnings(design, &mut b)
        .unwrap_or_else(|d| panic!("lowering: {d:?}"));
    let stats = b.geom_cache_stats();
    let mut out = String::new();
    // The lowering records the root last, or it is a member recorded before.
    let mut seen = std::collections::BTreeSet::new();
    for &(id, h) in &l.placements {
        if !seen.insert(id) {
            continue;
        }
        let brep = if b.solids_of(h).expect("solids").len() == 1 {
            b.exact_brep_bytes(h).expect("exact bytes")
        } else {
            let file = tempfile::NamedTempFile::new().expect("file");
            b.write_step(h, file.path()).expect("step");
            let text = std::fs::read_to_string(file.path()).expect("read");
            // (Its header names the file.)
            text[text.find("DATA;").expect("data")..].into()
        };
        let volume = b.volume(h).expect("volume").to_bits();
        out += &format!(
            "{id:?} {} bytes {} volume {volume:x} origins {:?}\n",
            brep.len(),
            datum_core::geom::fnv1a_hex(&brep),
            face_origins(design, &mut b, id, h)
        );
    }
    for w in &l.warnings {
        out += &format!("warning {:?} {:?} {}\n", w.code, w.span, w.message);
    }
    (out, stats)
}

/// The obligations' verdicts.
fn verdicts(design: &Design, cache: Option<&Path>) -> String {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(cache.map(PathBuf::from));
    b.set_geom_cache_min_build(Duration::ZERO);
    let report = discharge(design, &mut b);
    assert!(!report.results.is_empty(), "nothing to discharge");
    format!("{report:?}")
}

const CUT: &str = "import_geometry part \"part.step\";\n\
    fn main() { process fdm; emit cut(part, move(box(4mm, 4mm, 40mm), 1mm, 1mm, -10mm)); }";

// Value: protects=a part built on an import is read back without opening the STEP again while the file's content is the same, under any path, and built again when one byte differs; fails_when=the digest holds the path instead of the content (a moved file misses, an edited one is served the old geometry), or no digest at all (every build cuts again); why_new=imports used to have no digest; seam=none; no_claim=files read with external references (cli_verdict_cache_external_refs)
#[test]
fn an_import_is_known_by_its_content_not_its_path() {
    let cache = tempfile::tempdir().expect("cache");
    let cache = cache.path();
    let (dir, design) = project(&[("part.step", &part_file(20.0, "step"))], CUT);
    let fresh = lowered(&design, None).0;
    let (cold, stats) = lowered(&design, Some(cache));
    assert_eq!(cold, fresh, "cold");
    // The box and its move (they are cheap, but this backend keeps everything), the import and
    // the cut.
    assert_eq!((stats.hits, stats.stores), (0, 4), "{stats:?}");
    let (warm, stats) = lowered(&design, Some(cache));
    assert_eq!(warm, fresh, "warm");
    assert_eq!((stats.hits, stats.misses), (1, 0), "only the cut is read");

    // The same bytes elsewhere: the same part.
    let elsewhere = CUT.replace("part.step", "vendor/other name.step");
    let (_moved_dir, moved) = project(
        &[("vendor/other name.step", &part_file(20.0, "step"))],
        &elsewhere,
    );
    let (there, stats) = lowered(&moved, Some(cache));
    assert_eq!(
        (stats.hits, stats.misses),
        (1, 0),
        "another path: {stats:?}"
    );
    let bodies = |s: &str| {
        s.lines()
            .map(|l| l.split(" origins").next().map(str::to_string))
            .collect::<Vec<_>>()
    };
    assert_eq!(bodies(&there), bodies(&fresh));

    // The same path with other bytes: a miss, and the edited part.
    std::fs::write(dir.path().join("part.step"), part_file(21.0, "step")).expect("edit");
    let edited_fresh = lowered(&design, None).0;
    assert_ne!(edited_fresh, fresh);
    let (edited, stats) = lowered(&design, Some(cache));
    assert_eq!(
        edited, edited_fresh,
        "an edited file is never served the old part"
    );
    assert_eq!(stats.hits, 1, "only the moved box: {stats:?}");
    // And back: both contents have their entries.
    std::fs::write(dir.path().join("part.step"), part_file(20.0, "step")).expect("restore");
    let (back, stats) = lowered(&design, Some(cache));
    assert_eq!(back, fresh);
    assert_eq!((stats.hits, stats.misses), (1, 0), "{stats:?}");
}

// Value: protects=what selects the geometry in a file (the product, the format, whole file or members) is in the digest beside the file's content; fails_when=two products of one file, or a solid and an exploded assembly of one file, share an entry; why_new=imports used to have no digest; seam=none; no_claim=none
#[test]
fn one_file_read_differently_is_another_part() {
    let cache = tempfile::tempdir().expect("cache");
    let mut b = OcctBackend::new();
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("two.step");
    let small = b.box3(4.0, 5.0, 6.0).expect("box");
    let big = b.box3(7.0, 8.0, 9.0).expect("box");
    let big = b.translate(big, 20.0, 0.0, 0.0).expect("translate");
    let item = |handle, name: &str| AssemblyStepItem {
        handle,
        name: name.into(),
        rgb: [0.5, 0.5, 0.5],
    };
    b.write_step_assembly(&[item(small, "small"), item(big, "big")], "two", &path)
        .expect("two products");
    let file = std::fs::read(&path).expect("read");
    let mut seen = std::collections::BTreeSet::new();
    for item in [
        "import_geometry p \"two.step\";",
        "import_geometry p \"two.step#small\";",
        "import_geometry p \"two.step#big\";",
        "import_assembly p \"two.step\";",
    ] {
        let assembly = item.starts_with("import_assembly");
        let emit = if assembly {
            "emit p;"
        } else {
            "emit cut(p, box(30mm, 1mm, 1mm));"
        };
        let source = format!("{item}\nfn main() {{ process fdm; {emit} }}");
        let (_dir, design) = project(&[("two.step", &file)], &source);
        let fresh = lowered(&design, None).0;
        for pass in ["cold", "warm"] {
            let (got, stats) = lowered(&design, Some(cache.path()));
            assert_eq!(got, fresh, "{item} {pass}");
            assert_eq!(
                stats.misses == 0,
                pass == "warm",
                "{item} {pass}: {stats:?}"
            );
        }
        assert!(seen.insert(fresh), "{item} gave an earlier one's geometry");
    }
}

// Value: protects=an imported mesh is keyed like a STEP body and never served as anything but what its own build gives; fails_when=an STL's shell reads back inexactly or under a STEP's key; why_new=imports used to have no digest; seam=none; no_claim=none
#[test]
fn an_imported_mesh_reads_back_too() {
    let cache = tempfile::tempdir().expect("cache");
    let source = "import_geometry part \"part.stl\";\n\
                  fn main() { process fdm; emit move(part, 1mm, 2mm, 3mm); }";
    let (_dir, design) = project(&[("part.stl", &part_file(20.0, "stl"))], source);
    let fresh = lowered(&design, None).0;
    assert_eq!(lowered(&design, Some(cache.path())).0, fresh, "cold");
    let (warm, stats) = lowered(&design, Some(cache.path()));
    assert_eq!(warm, fresh, "warm");
    assert_eq!((stats.hits, stats.misses), (1, 0), "{stats:?}");
}

// Value: protects=a part read back whole still answers the obligations and warnings its own build records: the pocket a fit obligation measures lies INSIDE the emitted part and is not walked on a hit, and a cut_opt that missed warns every time; fails_when=the fit's operands are taken from the walk only (the pocket is then missing: INDETERMINATE instead of a verdict), or a warned shape is stored; why_new=these kinds used to have no digest; seam=Lowerer::place_fit_obligation_operands; no_claim=none
#[test]
fn a_part_read_back_keeps_its_fit_verdicts_and_warnings() {
    let head = "import_geometry plug \"plug.step\";\n\
        fn main() { process fdm;\n\
        let tray = box(60mm, 40mm, 25mm);\n\
        let pocket = pocket_to_fit(tray, plug.mate_outer, g6);\n\
        let cradle = insertion_bevel(pocket, pocket.edge_top, plug.mate_outer, 0.15mm, 3mm, g6);\n";
    for (emit, warned) in [
        ("emit cradle; }", false),
        ("emit cut(cradle, box(5mm, 5mm, 5mm)); }", false),
        (
            "emit cut_opt(cut(cradle, box(5mm, 5mm, 5mm)), move(box(1mm, 1mm, 1mm), 200mm, 0mm, 0mm)); }",
            true,
        ),
    ] {
        let cache = tempfile::tempdir().expect("cache");
        let (_dir, design) = project(&[("plug.step", &plug())], &format!("{head}{emit}"));
        let (fresh, _) = lowered(&design, None);
        assert_eq!(fresh.contains("W0491"), warned, "{fresh}");
        let checked = verdicts(&design, None);
        assert!(!checked.contains("Indeterminate"), "{checked}");
        for pass in ["cold", "warm"] {
            let (got, stats) = lowered(&design, Some(cache.path()));
            assert_eq!(got, fresh, "{emit} {pass}");
            assert_eq!(stats.hits > 0, pass == "warm", "{emit} {pass}: {stats:?}");
            assert_eq!(verdicts(&design, Some(cache.path())), checked, "{emit} {pass}");
        }
    }
}

// Value: protects=the parts of an assembly that hold an import are read back too, on the lowering's worker threads as on the walk, with every placement and origin of a fresh build; fails_when=a placed assembly's import has no key (the operands are walked, so only the leaf's and the booleans' keys help), or a worker loses the imported files' contents; why_new=imports used to have no digest; seam=none; no_claim=none
#[test]
fn placed_parts_with_an_import_are_read_back() {
    let source = "import_geometry part \"part.step\";\n\
        struct Pad { d: Length }\n\
        fn lid(x: Length) -> Solid {\n\
          let body = fuse(part, move(box(6mm, 6mm, 20mm), 12mm, 12mm, 1mm));\n\
          return cut(body, move(cylinder(3mm, 40mm, datum_z()), x, 3mm, -10mm)); }\n\
        fn main() { process fdm; let foot = box(30mm, 30mm, 2mm);\n\
          let a = lid(3mm); let b = lid(4mm); let c = lid(5mm);\n\
          let mark = box(1mm, 1mm, 1mm);\n\
          glue(provide(foot.head, Pad { d: 1mm }, move(mark, 0mm, 0mm, 2mm)),\n\
               provide(a.tail, Pad { d: 1mm }, mark));\n\
          emit assembly(foot, a, move(b, 40mm, 0mm, 0mm), move(c, 80mm, 0mm, 0mm)); }";
    let cache = tempfile::tempdir().expect("cache");
    let (_dir, design) = project(&[("part.step", &part_file(20.0, "step"))], source);
    assert!(!design.connectors.is_empty(), "no `fuse` is served whole");
    let fresh = lowered(&design, None).0;
    assert_eq!(lowered(&design, Some(cache.path())).0, fresh, "cold");
    let (warm, stats) = lowered(&design, Some(cache.path()));
    assert_eq!(warm, fresh, "warm");
    assert!(stats.hits > 0, "{stats:?}");
}
