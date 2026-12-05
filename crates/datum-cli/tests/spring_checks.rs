//! Spring diagnostics contribute to the existing assembly exit-code contract.

use std::process::Command;

#[test]
fn spring_obstruction_is_local_to_the_assembly_with_both_seats() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring.datum");
    std::fs::write(
        &path,
        r#"
struct Seat { d: Length }
fn main() {
    let marker = cylinder(1mm, 1mm, datum_z());
    let floor = box(24mm, 24mm, 4mm);
    let bump = move(box(2mm, 2mm, 2mm), 19mm, 11mm, 3.5mm);
    let base = fuse(floor, bump);
    let cap = box(24mm, 24mm, 4mm);
    let deck = move(marker, 0mm, 0mm, 36mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, marker));
    let a = provide(base.seat, Seat { d: 18mm }, move(marker, 12mm, 12mm, 4mm));
    let b = provide(cap.seat, Seat { d: 18mm }, move(marker, 12mm, 12mm, 0mm));
    spring(a, b, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh));
    let side = move(box(2mm, 2mm, 4mm), 28mm, 0mm, 0mm);
    glue(provide(base.side, Seat { d: 1mm }, marker), provide(side.mount, Seat { d: 1mm }, marker));
    let full = assembly(base, cap);
    let partial = assembly(base, side);
    emit full;
    emit partial;
}
"#,
    )
    .unwrap();
    let run = |cmd| {
        Command::new(env!("CARGO_BIN_EXE_datum"))
            .arg(cmd)
            .arg(&path)
            .output()
            .unwrap()
    };
    let checked = run("check");
    assert_eq!(
        checked.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&checked.stderr)
    );
    let assembled = run("assembly");
    let err = String::from_utf8_lossy(&assembled.stderr);
    let stdout = String::from_utf8_lossy(&assembled.stdout);
    assert!(
        stdout.contains("assembly `full`") && stdout.contains("assembly `partial`"),
        "{stdout}"
    );
    #[cfg(feature = "occt")]
    {
        assert_eq!(assembled.status.code(), Some(1), "{stdout}\n{err}");
        assert_eq!(err.matches("E0839").count(), 1, "{err}");
    }
    #[cfg(not(feature = "occt"))]
    {
        assert_eq!(assembled.status.code(), Some(3), "{stdout}\n{err}");
        assert!(err.contains("W0831") && !err.contains("E0839"), "{err}");
    }
}
