//! A NAMED (grouped, instanced) STEP is byte-deterministic within a process too: `datum
//! export` writes every union part in ONE process, and each file must equal what a separate
//! `datum build -o` (a fresh process, whose first named STEP it is) writes.
//!
//! One test in this binary: its first write IS a fresh process's.

use datum_core::geom::{AssemblyStepItem, GeometryBackend, Handle};
use datum_core::step_names::NamedNode;
use datum_occt::OcctBackend;

/// A sub-assembly of two rigid copies (one product placed twice) and a third, other part —
/// links of the assembly tree on two levels.
fn deliverable(b: &mut OcctBackend) -> (Handle, NamedNode) {
    let a = b.box3(10.0, 10.0, 10.0).expect("box");
    let c = b.box3(10.0, 10.0, 10.0).expect("box");
    let c = b.translate(c, 30.0, 0.0, 0.0).expect("move");
    let pair = b.compound(&[a, c]).expect("pair");
    let pin = b.cylinder(4.0, 12.0).expect("pin");
    let pin = b.translate(pin, 15.0, 20.0, 0.0).expect("move pin");
    let all = b.compound(&[pair, pin]).expect("deliverable");
    let leaf = |n: &str| NamedNode {
        name: n.into(),
        children: vec![],
    };
    let tree = NamedNode {
        name: "rig".into(),
        children: vec![
            NamedNode {
                name: "pair".into(),
                children: vec![leaf("left"), leaf("right")],
            },
            leaf("pin"),
        ],
    };
    (all, tree)
}

// Value: protects=each named STEP written in one process is byte-identical to the first one
// written (= a fresh process's): `datum export`'s files equal separate builds; fails_when=the
// writer numbers its assembly links (NAUO ids, product ids …) from a counter that runs for
// the whole process, so the second named STEP of an export differs from `datum build -o`;
// why_new=every determinism test compared the first write of a process only; seam=none;
// no_claim=the plain and assembled STEP writers (not named)
#[test]
fn every_named_step_of_a_process_equals_its_first() {
    let dir = std::env::temp_dir().join(format!("datum_named_step_det_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    let mut written: Vec<Vec<u8>> = Vec::new();
    for round in 0..3 {
        // A fresh backend each time, as `export` lowers each part; and the same backend twice.
        let mut b = OcctBackend::new();
        b.set_geom_cache_dir(None);
        for k in 0..2 {
            let (h, tree) = deliverable(&mut b);
            let path = dir.join(format!("rig_{round}_{k}.step"));
            b.write_step_named(h, &tree, &path)
                .expect("write named STEP");
            let bytes = std::fs::read(&path).expect("read back");
            // The file names itself in its header: compare with the name normalized.
            let text = String::from_utf8_lossy(&bytes).replace(&format!("rig_{round}_{k}"), "rig");
            written.push(text.into_bytes());
        }
    }
    same_as_first("named STEP", &written);
    // The assembled STEP (`datum assembly -o`) links its members the same way.
    let mut assembled: Vec<Vec<u8>> = Vec::new();
    for k in 0..3 {
        let mut b = OcctBackend::new();
        b.set_geom_cache_dir(None);
        let items: Vec<AssemblyStepItem> = ["left", "right", "pin"]
            .iter()
            .enumerate()
            .map(|(i, n)| AssemblyStepItem {
                handle: {
                    let h = b.box3(10.0, 10.0, 10.0).expect("box");
                    b.translate(h, 30.0 * i as f64, 0.0, 0.0).expect("move")
                },
                name: (*n).into(),
                rgb: [0.5, 0.5, 0.5],
            })
            .collect();
        let path = dir.join(format!("asm_{k}.step"));
        b.write_step_assembly(&items, "rig", &path)
            .expect("write assembled STEP");
        assembled.push(std::fs::read(&path).expect("read back"));
    }
    same_as_first("assembled STEP", &assembled);
    let _ = std::fs::remove_dir_all(&dir);
}

fn same_as_first(what: &str, written: &[Vec<u8>]) {
    let first = &written[0];
    for (i, w) in written.iter().enumerate().skip(1) {
        if w != first {
            let a = String::from_utf8_lossy(first);
            let b = String::from_utf8_lossy(w);
            let diff: Vec<(&str, &str)> = a
                .lines()
                .zip(b.lines())
                .filter(|(x, y)| x != y)
                .take(6)
                .collect();
            panic!("{what} #{i} differs from the first one written: {diff:#?}");
        }
    }
}
