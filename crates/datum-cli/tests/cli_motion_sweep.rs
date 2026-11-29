//! The motion sweep (`datum_core::motion_check`) through the real CLI: what it may and may
//! not certify between its samples. Requires the default `occt` feature.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_cli_motion_sweep_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn run(args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let mut text = String::from_utf8_lossy(&out.stdout).to_string();
    text.push_str(&String::from_utf8_lossy(&out.stderr));
    (out.status.code(), text)
}

fn write(dir: &std::path::Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.to_string_lossy().to_string()
}

/// A sleeve on a 2.1 m rod, keyed (`rail`) over 0..2000 mm, stopped by the rod's top bar and
/// a cap glued under it. A 1 mm lug on the sleeve passes a 1 mm plate hung from the top bar:
/// they overlap while the rail is between about 1502 and 1504 mm (`at 1503mm` collides). The
/// sweep's 400 samples are 3.9 to 7.8 mm apart, none of them inside that window.
const LONG_RAIL: &str = r#"
struct S { d: Length }
struct Cap { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 2100mm, datum_z());
    let top = move(box(50mm, 6mm, 10mm), -45mm, -3mm, 2100mm);
    let post = move(box(5mm, 20mm, 610mm), -45mm, -3mm, 1500mm);
    let arm = move(box(70mm, 5mm, 1mm), -45mm, 12mm, 1507.5mm);
    let plate = move(box(10mm, 27mm, 1mm), 15mm, -10mm, 1507.5mm);
    let base = fuse(rod, top, post, arm, plate);
    let foot = cylinder(10mm, 0.2mm, datum_z());
    let cap = move(cylinder(30mm, 3mm, datum_z()), 0mm, 0mm, -3mm);
    let seat = cylinder(30mm, 0.2mm, datum_z());
    let ring = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let lug = move(box(20mm, 4mm, 1mm), 10mm, -2mm, 4.5mm);
    let sleeve = fuse(ring, lug);
    let g = provide(base.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 2100mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    rail(g, c, 0mm, 2000mm, AT);
    glue(provide(base.foot, Cap { d: 10mm }, foot), provide(cap.top, Cap { d: 10mm }, seat));
    let demo = assembly(base, sleeve, cap);
    emit demo;
}
"#;

// Value: protects=a sweep whose refinement stops at its sample cap never passes a pair it cannot certify between samples; fails_when=finish() reads a pair uncertified across a coarse (capped) interval as a sampled PASS, so the lug crossing the plate between two samples exits 0; why_new=no test swept a motion long enough to reach MAX_SAMPLES; seam=none; no_claim=does not pin which coarse interval is named first
#[test]
fn a_capped_sweep_never_passes_a_pair_it_cannot_certify() {
    let dir = scratch("long_rail");
    // The collision is real: at 1503 mm the build pose itself collides.
    let at = write(&dir, "at.datum", &LONG_RAIL.replace("AT", "1503mm"));
    let (code, out) = run(&["assembly", &at]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("FAIL: parts #0 / #1"), "{out}");
    // Swept from its 25 mm pose, the samples miss it: never a pass.
    let f = write(&dir, "long.datum", &LONG_RAIL.replace("AT", "25mm"));
    let (code, out) = run(&["assembly", &f]);
    assert!(!out.contains("PASS: motion of rail #0"), "{out}");
    assert_ne!(code, Some(0), "{out}");
    assert!(out.contains("INDETERMINATE: motion of rail #0 from 0.000mm to 2000.000mm (400 samples"), "{out}");
    assert!(
        out.contains("INDETERMINATE: `base` / `sleeve` — not certified clear between the samples at driver")
            && out.contains("the sweep reached its 400-sample cap with a step there above 0.25mm"),
        "{out}"
    );
    assert_eq!(code, Some(3), "{out}");
}
