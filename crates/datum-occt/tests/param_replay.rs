//! The parametric model REPLAY check (`datum_param::replay`, `docs/targets/MODEL.md` §8):
//! every hand-built golden model (`crates/datum-param/tests/models/`) replayed through the
//! OCCT backend at its default point and at the Fusion acceptance's changed point, compared
//! with datum's own build of the matching `.datum` source at the same values (volume, area,
//! tight box, centroid within 1e-6 relative).
//!
//! Run with `--nocapture` for the per-case deviation table.

#[path = "../../datum-param/tests/models/mod.rs"]
mod models;

use std::collections::BTreeMap;
use std::path::PathBuf;

use datum_core::ir::ShapeKind;
use datum_core::param::compile_parametric;
use datum_core::pipeline::CompileInput;
use datum_occt::OcctBackend;
use datum_param::model::*;
use datum_param::replay::{
    check_against_datum, deviations, Comparison, DatumMapping, DatumSource, Deviation,
};

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The datum source each golden case mirrors.
fn source_of(case: &str) -> PathBuf {
    match case {
        "probe" | "probe_primitives" => repo().join("docs/targets/fusion/spike/probe.datum"),
        "pegboard" | "pegboard_peg" => {
            repo().join("crates/datum-param/tests/acceptance/pegboard.datum")
        }
        "sweep64" => repo().join("crates/datum-param/tests/acceptance/sweep.datum"),
        "loft64" => repo().join("crates/datum-param/tests/acceptance/loft.datum"),
        c => repo().join(format!("crates/datum-param/tests/acceptance/{c}.datum")),
    }
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

fn point(values: &[(&str, Quantity)]) -> BTreeMap<String, Quantity> {
    values.iter().map(|(n, q)| (n.to_string(), *q)).collect()
}

/// The datum shapes of a case: a single part is its root (component 0 and its one
/// occurrence); the pegboard assembly is `assembly(b, p1, p2)` — the union's members are
/// the base, the peg, and the three occurrences.
fn mapping(case: &str, path: &std::path::Path) -> DatumMapping {
    let pc = compile_parametric(CompileInput::Path(path), None, &BTreeMap::new());
    let design = pc
        .design
        .as_ref()
        .unwrap_or_else(|| panic!("{case}: {:?}", pc.diagnostics));
    let root = pc.root.expect("a deliverable root");
    if case.starts_with("pegboard") {
        let members = &design.shapes[root.0].inputs;
        assert!(matches!(design.shapes[root.0].kind, ShapeKind::Union));
        assert!(matches!(
            design.shapes[members[0].0].kind,
            ShapeKind::Box { .. }
        ));
        assert!(matches!(
            design.shapes[members[1].0].kind,
            ShapeKind::Cylinder { .. }
        ));
        assert!(matches!(
            design.shapes[members[2].0].kind,
            ShapeKind::Cylinder { .. }
        ));
        return DatumMapping {
            components: vec![(ComponentId(0), members[0]), (ComponentId(1), members[1])],
            occurrences: (0..3).map(|i| (OccPath(vec![i]), members[i])).collect(),
        };
    }
    DatumMapping {
        components: vec![(ComponentId(0), root)],
        occurrences: vec![(OccPath(vec![0]), root)],
    }
}

/// Check `model` against `case`'s source at the default and the changed point; print
/// the largest relative difference per comparison.
fn check(case: &str, model: &ParamModel, changes: &[(&str, Quantity)]) -> Vec<Comparison> {
    let path = source_of(case);
    let map = mapping(case, &path);
    let points = [BTreeMap::new(), point(changes)];
    let mut b = backend();
    let source = DatumSource {
        input: CompileInput::Path(&path),
        function: None,
    };
    let cs = check_against_datum(model, source, &map, &points, &mut b);
    for c in &cs {
        let at = if c.point == 0 { "default" } else { "changed" };
        match &c.outcome {
            Ok((d, r)) => {
                let worst = |names: &[&str]| {
                    d.differences(r)
                        .into_iter()
                        .filter(|(n, ..)| names.iter().any(|p| n.starts_with(p)))
                        .map(|(.., rel)| rel)
                        .fold(0.0, f64::max)
                };
                eprintln!(
                    "{case:<16} {at:<8} {:<22} volume {:+.3e} ({:.3e})  area {:.3e}  bbox {:.3e}  centroid {:.3e}  [V {:.4} mm3]",
                    c.site,
                    (r.volume - d.volume) / d.volume,
                    worst(&["volume"]),
                    worst(&["area"]),
                    worst(&["bbox"]),
                    worst(&["centroid"]),
                    d.volume
                );
            }
            Err(e) => eprintln!("{case:<16} {at:<8} {:<22} FAILED {e}", c.site),
        }
    }
    cs
}

fn assert_reproduces(case: &str, model: &ParamModel, changes: &[(&str, Quantity)]) {
    let cs = check(case, model, changes);
    let devs: Vec<Deviation> = deviations(&cs);
    assert!(
        devs.is_empty(),
        "{case}: the replay deviates from datum:\n{}",
        devs.iter()
            .map(|d| d.to_string())
            .collect::<Vec<_>>()
            .join("\n")
    );
}

#[test]
fn the_box_golden_model_reproduces_datum() {
    assert_reproduces("derived", &models::derived(), &models::changes("derived"));
}

#[test]
fn a_frozen_body_replays_through_build_brep() {
    assert_reproduces(
        "frozen_join",
        &models::frozen_join(),
        &models::changes("frozen_join"),
    );
}
