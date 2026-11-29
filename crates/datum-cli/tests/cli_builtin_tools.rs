//! The built-ins that replace hand-written OCCT tools (an agent never needs a C++ helper to
//! finish a design): a union deliverable exports as a NAMED, grouped STEP (one sub-assembly
//! per nested union, one named component per member, rigid copies one product);
//! `interference(x)` checks every pair of solids of `x` and names the overlapping ones;
//! `import_geometry x "f.stp#product";` reads one product of a STEP file (E0498 when there
//! is none of that name). Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_builtin_tools_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// Run `datum <args...>` (geometry cache off: these tests are about the outputs):
/// (exit code, stdout, stderr).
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

fn write(dir: &Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.to_string_lossy().into_owned()
}

/// Every `'name'` of one STEP entity type, in file order.
fn entity_names(step: &str, entity: &str) -> Vec<String> {
    let needle = format!("{entity}('");
    step.match_indices(&needle)
        .map(|(i, _)| {
            let rest = &step[i + needle.len()..];
            rest[..rest.find('\'').unwrap_or(0)].to_string()
        })
        .collect()
}

const LAYOUT: &str = r#"
fn pin() -> Solid { return cylinder(4mm, 10mm, datum_z()); }
fn plate() -> Solid { return box(40mm, 20mm, 3mm); }
fn main() {
    let p = pin();
    let stifte = [move(p, 5mm + i * 10mm, 10mm, 3mm) for i in 0..3];
    let grundplatte = plate();
    let deckel = move(plate(), 0mm, 0mm, 13mm);
    let gruppe = union(..stifte);
    emit union(grundplatte, gruppe, deckel);
}
"#;

#[test]
fn a_union_exports_as_a_named_grouped_step() {
    let dir = unique_tmp("named");
    let src = write(&dir, "layout.datum", LAYOUT);
    let out = dir.join("layout.step");
    let (code, stdout, stderr) = run(&["build", &src, "-o", out.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    let step = std::fs::read_to_string(&out).expect("read STEP");
    // The components carry the source names: the bindings, the spread's elements.
    for name in [
        "grundplatte",
        "gruppe",
        "stifte 1",
        "stifte 2",
        "stifte 3",
        "deckel",
    ] {
        assert!(
            step.contains(&format!("'{name}'")),
            "the STEP names no `{name}`:\n{}",
            entity_names(&step, "PRODUCT").join(", ")
        );
    }
    // Rigid copies are ONE product each: the three pins share `stifte`, the two plates
    // `grundplatte` (the first instance names it).
    let products = entity_names(&step, "PRODUCT");
    assert_eq!(
        products.iter().filter(|n| n.as_str() == "stifte").count(),
        1,
        "{products:?}"
    );
    assert!(!products.iter().any(|n| n == "deckel"), "{products:?}");
    // Byte-deterministic: a second build writes the same file.
    let out2 = dir.join("again").join("layout.step");
    std::fs::create_dir_all(out2.parent().expect("parent")).expect("mkdir");
    let (code, _, stderr) = run(&["build", &src, "-o", out2.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "{stderr}");
    assert_eq!(
        std::fs::read(&out).expect("read"),
        std::fs::read(&out2).expect("read"),
        "the named STEP is not byte-deterministic"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

const OVERLAP: &str = r#"
fn main() {
    process fdm;
    let a = box(10mm, 10mm, 10mm);
    let b = move(box(10mm, 10mm, 10mm), 5mm, 0mm, 0mm);
    let c = move(box(10mm, 10mm, 10mm), 10mm, 0mm, 0mm);
    let d = move(box(10mm, 10mm, 10mm), 40mm, 0mm, 0mm);
    let stack = [move(box(10mm, 10mm, 10mm), 0mm, 30mm, i * 10mm) for i in 0..3];
    let touching = union(..stack);
    let clash = union(a, b, d);
    let chain = union(a, c, d);
    emit union(touching, clash, chain);
    obligation(interference(touching) <= 0.0, fdm);
    obligation(interference(chain) <= 0.0, fdm);
    obligation(interference(clash) <= 0.0, fdm);
}
"#;

#[test]
fn interference_within_names_the_overlapping_pair() {
    let dir = unique_tmp("within");
    let src = write(&dir, "overlap.datum", OVERLAP);
    let (code, stdout, stderr) = run(&["verify", &src]);
    let all = format!("{stdout}{stderr}");
    assert_eq!(code, Some(1), "{all}");
    // Stacked blocks touch (no volume shared); a and c touch at x = 10: both pass.
    assert!(all.contains("PASS: interference(touching) <= 0"), "{all}");
    assert!(all.contains("PASS: interference(chain) <= 0"), "{all}");
    // a and b share 5 × 10 × 10 mm: the report names the pair and where it meets.
    assert!(
        all.contains("FAIL: interference(clash) <= 0")
            && all.contains("measured interference 500mm³")
            && all.contains("1 overlapping pair: a <-> b: 500mm³ at (7.5, 5, 5)"),
        "{all}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=`interference(x) <= 0` FAILS on the overlap of an imported STL member and names the pair; fails_when=the per-solid split skips the mesh (an STL reads as triangle faces, no solid) and the obligation PASSES on a 500 mm³ overlap; why_new=the OVERLAP design holds solids only; seam=import_geometry .stl -> discharge_within; no_claim=open or hollow meshes (datum-occt tests/common_volume_overlap.rs).
#[test]
fn interference_within_counts_an_imported_stl_member() {
    let dir = unique_tmp("within_stl");
    let cube = write(
        &dir,
        "cube.datum",
        "fn main() {\n    emit box(10mm, 10mm, 10mm);\n}\n",
    );
    let stl = dir.join("cube.stl");
    let (code, _, stderr) = run(&["build", &cube, "-o", stl.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "{stderr}");
    let src = write(
        &dir,
        "layout.datum",
        "import_geometry cube \"cube.stl\";\nfn main() {\n    process fdm;\n    let block = move(box(10mm, 10mm, 10mm), 5mm, 0mm, 0mm);\n    let layout = union(cube, block);\n    emit layout;\n    obligation(interference(layout) <= 0.0, fdm);\n}\n",
    );
    let (code, stdout, stderr) = run(&["verify", &src]);
    let all = format!("{stdout}{stderr}");
    assert_eq!(code, Some(1), "{all}");
    assert!(
        all.contains("FAIL: interference(layout) <= 0")
            && all.contains("measured interference 500mm³")
            && all.contains("cube <-> block: 500mm³"),
        "{all}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn import_geometry_reads_one_named_product() {
    let dir = unique_tmp("product");
    // A two-product assembly STEP, written by datum itself.
    let asm = write(
        &dir,
        "asm.datum",
        "fn main() {\n    let klein = box(2mm, 2mm, 2mm);\n    let gross = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);\n    emit union(klein, gross);\n}\n",
    );
    let asm_step = dir.join("vendor.step");
    let (code, _, stderr) = run(&["build", &asm, "-o", asm_step.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "{stderr}");
    // Only `gross` is imported, at its place (x = 20 … 30): a probe inside it overlaps `g`, a
    // probe inside `klein` (at the origin) does not.
    let pick = write(
        &dir,
        "pick.datum",
        "import_geometry g \"vendor.step#gross\";\nfn main() {\n    process fdm;\n    let in_gross = move(box(1mm, 1mm, 1mm), 25mm, 5mm, 5mm);\n    let in_klein = move(box(1mm, 1mm, 1mm), 0.5mm, 0.5mm, 0.5mm);\n    emit union(g, in_gross, in_klein);\n    obligation(interference(g, in_gross) >= 0.999, fdm);\n    obligation(interference(g, in_klein) <= 0.0, fdm);\n}\n",
    );
    let (code, stdout, stderr) = run(&["verify", &pick]);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    // A product the file does not hold is E0498, at build time.
    let missing = write(
        &dir,
        "missing.datum",
        "import_geometry g \"vendor.step#mittel\";\nfn main() {\n    emit g;\n}\n",
    );
    let out = dir.join("missing.step");
    let (code, stdout, stderr) = run(&["build", &missing, "-o", out.to_str().expect("utf-8")]);
    assert_eq!(code, Some(1), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(
        stderr.contains("E0498") && stderr.contains("mittel"),
        "{stderr}"
    );
    // A selector on an STL asset is E0447 (static: `check` rejects it).
    let stl = write(
        &dir,
        "stl.datum",
        "import_geometry g \"vendor.stl#gross\";\nfn main() {\n    emit g;\n}\n",
    );
    let (code, _, stderr) = run(&["check", &stl]);
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("E0447"), "{stderr}");
    let _ = std::fs::remove_dir_all(&dir);
}
