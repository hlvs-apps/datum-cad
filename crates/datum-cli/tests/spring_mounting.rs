//! The working pose alone cannot prove a spring can be installed.

#![cfg(feature = "occt")]

use std::process::Command;

const CAPTURED: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin);
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let cap = cut(box(48mm, 24mm, 4mm), hole);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 44mm, 12mm, 36mm);
    let top = move(marker, 44mm, 12mm, 0mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, top));
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(rod, 0.7mm));
    emit assembly(base, cap);
}
"#;

fn assemble(src: &str, expected: i32) -> (String, String) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("mounting.datum");
    std::fs::write(&path, src).unwrap();
    let run = |cmd| {
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .arg(cmd)
            .arg(&path)
            .output()
            .unwrap();
        (
            out.status.code(),
            String::from_utf8(out.stdout).unwrap(),
            String::from_utf8(out.stderr).unwrap(),
        )
    };
    let (status, out, err) = run("check");
    assert_eq!(status, Some(0), "{out}\n{err}");
    let (status, out, err) = run("assembly");
    assert_eq!(status, Some(expected), "{out}\n{err}");
    (out, err)
}

#[test]
fn captured_rod_coil_is_seated_compressed_and_released_in_order() {
    let (out, _) = assemble(CAPTURED, 0);
    let seat = out
        .find("Seat the relaxed spring #0 on `base` at (12, 12, 4) mm")
        .unwrap();
    let compress = out
        .find("Compress the spring by 6 mm with ≈ 39.79 N")
        .unwrap();
    let secure = out.find("Bond `cap` to `base` with adhesive").unwrap();
    let release = out.find("Release the preload hold on spring #0").unwrap();
    assert!(
        seat < compress && compress < secure && secure < release,
        "{out}"
    );
}

#[test]
fn lip_obstructs_relaxed_entry_only() {
    // The cap's notch clears the obstruction on its approach. The lip sits
    // above even the relaxed coil's seated height, across its entry path.
    let src = CAPTURED
        .replace(
            "let base = fuse(box(48mm, 24mm, 4mm), post, pin);",
            r#"
    let tower = move(box(2mm, 8mm, 50mm), 0mm, 8mm, 3mm);
    let lip = move(box(5mm, 8mm, 4mm), 1mm, 8mm, 49mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, tower, lip);
"#,
        )
        .replace(
            "let cap = cut(box(48mm, 24mm, 4mm), hole);",
            r#"
    let notch = move(box(8mm, 10mm, 6mm), -1mm, 7mm, -1mm);
    let cap = cut(cut(box(48mm, 24mm, 4mm), hole), notch);
"#,
        );
    let (out, err) = assemble(&src, 1);
    assert!(
        out.contains("NO-ORDER") && out.contains("relaxed spring entry"),
        "{out}"
    );
    assert!(err.contains("E0840") && !err.contains("E0839"), "{err}");
}

#[test]
fn sideways_closure_has_no_bounded_compression_stroke() {
    // The cap clears the shortened rod and slides onto its bond from the side.
    let src = CAPTURED.replace("13mm, 34mm", "13mm, 31mm").replace(
        "let marker = cylinder(1mm, 1mm, datum_z());",
        "let marker = rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg);",
    );
    let (out, err) = assemble(&src, 3);
    assert!(
        out.contains("the seat path is not a traceable coaxial translation"),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

#[test]
fn brace_that_would_cross_the_installed_coil_goes_in_first() {
    // The brace approaches from the left to bond onto its tower. Its straight
    // path intersects the loaded coil, although the final poses are separate.
    let src = CAPTURED
        .replace(
            "let base = fuse(box(48mm, 24mm, 4mm), post, pin);",
            r#"
    let tower = move(box(2mm, 1.5mm, 24mm), 25mm, 3mm, 3mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, tower);
    let brace = move(box(3mm, 1.5mm, 10mm), 22mm, 3mm, 14mm);
    let locator = rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg);
    let side = move(locator, 25mm, 4mm, 20mm);
    glue(provide(base.side, Seat { d: 1mm }, side), provide(brace.side, Seat { d: 1mm }, side));
"#,
        )
        .replace("assembly(base, cap)", "assembly(base, brace, cap)");
    let (out, _) = assemble(&src, 0);
    let brace = out.find("Bond `brace` to `base` with adhesive").unwrap();
    let seat = out.find("Seat the relaxed spring #0").unwrap();
    assert!(brace < seat, "{out}");
}
