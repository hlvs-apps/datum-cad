//! Spring binding and short-travel errors must stop both CLI entry points.

use std::process::Command;

#[test]
fn invalid_spring_sites_exit_one_before_assembly() {
    let source = r#"
struct Seat { d: Length }
fn main() {
    let a = box(25mm, 25mm, 5mm);
    let b = box(25mm, 25mm, 5mm);
    let origin = cylinder(1mm, 1mm, datum_z());
    let deck = move(origin, 0mm, 0mm, 22mm);
    let seat = move(origin, 0mm, 0mm, 5mm);
    glue(provide(a.deck, Seat { d: 1mm }, deck), provide(b.deck, Seat { d: 1mm }, origin));
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(provide(a.seat, Seat { d: 18mm }, seat), provide(b.seat, Seat { d: 18mm }, origin), coil);
    EMIT
}
"#;
    let dir = tempfile::tempdir().expect("spring fixtures directory");
    for (name, emits, code) in [
        ("missing", "emit box(1mm, 1mm, 1mm);", "E0831"),
        ("straddled", "emit a; emit b;", "E0831"),
        ("short", "emit assembly(a, b);", "E0833"),
    ] {
        let file = dir.path().join(format!("{name}.datum"));
        std::fs::write(&file, source.replace("EMIT", emits)).expect("write the source fixture");
        for command in ["check", "assembly"] {
            let output = Command::new(env!("CARGO_BIN_EXE_datum"))
                .arg(command)
                .arg(&file)
                .output()
                .expect("run datum");
            let stderr = String::from_utf8_lossy(&output.stderr);
            assert_eq!(output.status.code(), Some(1), "{command} {name}: {stderr}");
            assert!(stderr.contains(code), "{command} {name}: {stderr}");
        }
    }
}
