//! The exact bytes of a shape (`OcctBackend::exact_brep_bytes`) name it in every cache. So the same source has to give the
//! same bytes in every process and on any number of threads, and they have to tell all of the shape.

use std::path::Path;
use std::process::Command;

use datum_core::geom::{fnv1a_hex, GeometryBackend, Handle};
use datum_occt::OcctBackend;

/// Shapes of every origin: primitives, booleans with round and slanted faces, moves on moves, a mirror image, a group with
/// a part that is there twice, an imported body.
fn shapes(b: &mut OcctBackend) -> Vec<(&'static str, Handle)> {
    let plate = b.box3(30.0, 20.0, 5.0).expect("box");
    let hole = b.cylinder(6.0, 20.0).expect("cylinder");
    let hole = b.translate(hole, 10.0, 10.0, -5.0).expect("move");
    let sunk = b.cone(12.0, 4.0, 8.0).expect("cone");
    let sunk = b.translate(sunk, 22.0, 9.0, -1.0).expect("move");
    let part = b.cut(plate, hole).expect("cut");
    let part = b.cut(part, sunk).expect("cut");
    let ball = b.sphere(9.0).expect("sphere");
    let ball = b.translate(ball, 5.0, 10.0, 4.0).expect("move");
    let part = b.fuse(part, ball).expect("fuse");
    let turned = b.rotate(part, 0.3, 0.5, 0.7, 0.65).expect("turn");
    let turned = b.translate(turned, 0.1, -0.2, 0.3).expect("move");
    let turned = b.rotate(turned, 0.0, 0.0, 1.0, 1.5).expect("turn");
    let pair = b.compound(&[part, turned, part]).expect("group");
    let file =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/periodic_bspline_cylinder.step");
    let (read, _) = b.import_step(&file).expect("import");
    let read = b.rotate(read, 1.0, 0.0, 0.0, 0.2).expect("turn");
    vec![
        ("part", part),
        ("turned", turned),
        ("pair", pair),
        ("read", read),
    ]
}

/// The bytes of the shapes, by name.
fn all_bytes() -> Vec<(&'static str, Vec<u8>)> {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let shapes = shapes(&mut b);
    let bytes = |(name, h)| (name, b.exact_brep_bytes(h).expect("bytes that read back"));
    shapes.into_iter().map(bytes).collect()
}

/// Says in a process of its own what the bytes are.
#[test]
#[ignore = "started by the_same_shape_has_the_same_bytes_in_every_process"]
fn say_the_bytes() {
    for (name, bytes) in all_bytes() {
        // (The harness may have begun the line.)
        println!("\nbytes {name} {} {}", bytes.len(), fnv1a_hex(&bytes));
    }
}

// Value: protects=the bytes that name a shape in the caches are the same whenever and wherever it is built: in this process again, in another one, on one thread and on many; fails_when=they hold an address, the order of a hash map or a counter, or a thread that comes first decides something; why_new=no test compared two processes; seam=none; no_claim=sweeps, lofts and fillets, whose files are compared in build_ways.
#[test]
fn the_same_shape_has_the_same_bytes_in_every_process() {
    let here = all_bytes();
    assert!(here == all_bytes(), "built twice in one process");
    let said: String = here
        .iter()
        .map(|(name, bytes)| format!("bytes {name} {} {}\n", bytes.len(), fnv1a_hex(bytes)))
        .collect();
    for threads in ["1", "3", "24"] {
        let test = std::env::current_exe().expect("this test");
        let child = Command::new(test)
            .args(["--ignored", "--exact", "--nocapture", "say_the_bytes"])
            .env("RAYON_NUM_THREADS", threads)
            .env("OCCT_THREADS", threads)
            .output()
            .expect("another process");
        let out = String::from_utf8_lossy(&child.stdout);
        let there: String = (out.lines())
            .filter(|line| line.starts_with("bytes "))
            .map(|line| format!("{line}\n"))
            .collect();
        assert_eq!(there, said, "{threads} threads: {child:?}");
    }
}
