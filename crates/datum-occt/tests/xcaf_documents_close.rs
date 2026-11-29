//! Every XCAF document the shim opens (a STEP inspect, a `#product` import, a named or
//! assembly STEP write) is closed again, also when the operation fails part-way: an
//! exception after `NewDocument` used to skip `app->Close(doc)`, leaking the document —
//! and every shape it holds — for the life of the process. One test in its own binary: the
//! count is process-wide.

mod common;

use datum_core::geom::{AssemblyStepItem, GeometryBackend, Handle};
use datum_occt::OcctBackend;

use common::{nested_step, scratch};

// Value: protects=a failed XCAF read or write leaves no document open (no process-lifetime leak of the document and its shapes in a long `datum` run, the GUI, or a test process); fails_when=an exception thrown after NewDocument skips app->Close (an assembly STEP with an invalid member handle, a product tree refused by the walk's bounds); why_new=nothing counted open documents; seam=none; no_claim=documents OCCT itself caches outside the application session.
#[test]
fn a_failed_xcaf_operation_closes_its_document() {
    let dir = scratch("close");
    let mut b = OcctBackend::new();
    let before = datum_occt::xcaf_open_documents();
    let open = || datum_occt::xcaf_open_documents();

    // The assembly writer opens its document, then meets a member handle that names no
    // shape and throws.
    let cube = b.box3(1.0, 1.0, 1.0).expect("box");
    let items = [
        AssemblyStepItem {
            handle: cube,
            name: "cube".into(),
            rgb: [1.0, 0.0, 0.0],
        },
        AssemblyStepItem {
            handle: Handle(987_654),
            name: "ghost".into(),
            rgb: [0.0, 0.0, 1.0],
        },
    ];
    let err = b
        .write_step_assembly(&items, "pair", &dir.join("pair.step"))
        .expect_err("an invalid member handle");
    assert!(err.message.contains("handle"), "{}", err.message);
    assert_eq!(
        open(),
        before,
        "the failed assembly write left its document open"
    );

    // Reads refused by the product-tree bounds, after the document was opened.
    let deep = nested_step(&dir, 70, 1, true);
    b.import_step_bodies(&deep).expect_err("a too-deep tree");
    b.import_step_product(&deep, "absent")
        .expect_err("a too-deep tree");
    let wide = nested_step(&dir, 30, 2, false);
    b.import_step_bodies(&wide).expect_err("2^30 instances");
    assert_eq!(open(), before, "a refused STEP read left its document open");

    // A successful write and read close theirs too.
    b.write_step_assembly(&items[..1], "single", &dir.join("single.step"))
        .expect("a valid assembly write");
    b.import_step_bodies(&dir.join("single.step"))
        .expect("inspect the written assembly");
    assert_eq!(open(), before, "an XCAF document was left open");
    let _ = std::fs::remove_dir_all(&dir);
}
