//! The backend's LOWERING MEMO (`datum_core::geom::LoweringMemo`, `DATUM_LOWERING_MEMO`):
//! `datum assembly`'s checks share one backend and lower their view once; switched off,
//! every check lowers it again — with exactly the same report.

use std::process::Command;

/// A four-bar linkage: its collision, motion, accessibility and insertion checks all lower
/// the same check view on the shared backend.
const FOURBAR: &str = r#"
struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

/// `datum assembly <src>` with `DATUM_LOWERING_MEMO` = `memo` (`None`: unset): exit code and
/// stdout.
fn assembly(src: &str, memo: Option<&str>) -> (Option<i32>, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(["assembly", src])
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env_remove("DATUM_LOWERING_MEMO");
    if let Some(v) = memo {
        c.env("DATUM_LOWERING_MEMO", v);
    }
    let out = c.output().expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
    )
}

// Value: protects=switching the lowering memo off (`DATUM_LOWERING_MEMO=off`) changes no
// verdict of `datum assembly` — the memo only saves kernel time; fails_when=a memoized
// lowering differs from a fresh one (a stale or foreign entry served), or the switch breaks
// the run; why_new=the memo had no off switch to compare against; seam=none; no_claim=that
// the memo is hit (geom::lowering_memo_tests)
#[test]
fn the_assembly_report_is_the_same_with_the_lowering_memo_off() {
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_lowering_memo_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    let src = dir.join("linkage.datum");
    std::fs::write(&src, FOURBAR).expect("write source");
    let src = src.display().to_string();
    let (code_on, on) = assembly(&src, None);
    assert!(code_on.is_some(), "{on}");
    assert!(on.contains("PASS: motion of pivot #0"), "{on}");
    assert!(
        on.contains("ORDERED: a collision-free insertion order exists"),
        "{on}"
    );
    let (code_off, off) = assembly(&src, Some("off"));
    assert_eq!(code_off, code_on);
    assert_eq!(off, on);
}
