//! The parametric export of ASSEMBLIES (`datum_param::export`, `docs/targets/MODEL.md` §3)
//! checked on the OCCT backend with the replay (`datum_param::replay`): every assembly
//! example is lowered to its component tree, then the model is replayed and compared with
//! datum's own build — each made component against its part's root in its own frame (what
//! `datum export` writes), each member occurrence against datum's PLACED member (its solved
//! pose, what `datum assembly -o` writes). At a moved parameter the occurrences that deviate
//! are exactly the ones the export warned about (`W0920`).

use std::collections::BTreeMap;
use std::path::PathBuf;

use datum_core::pipeline::CompileInput;
use datum_core::units::Quantity;
use datum_occt::OcctBackend;
use datum_param::export::{lower, prepare, LowerOptions, Lowered};
use datum_param::lower::assembly::{Placed, Source};
use datum_param::replay::{compare_with_datum, DatumMapping, DatumSource, Deviation};

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

/// The replay mapping of a lowered deliverable: every made / reference component to its
/// first copy's shape, every member occurrence to its member shape (fasteners and nuts have
/// no member shape and are not mapped).
fn mapping(l: &Lowered) -> DatumMapping {
    let mut m = DatumMapping::default();
    for (pc, id) in l.plan.components.iter().zip(&l.deliverable.components) {
        if let Source::Made(s) | Source::Reference(s) = pc.source {
            m.components.push((*id, s));
        }
    }
    for (occ, path) in l.plan.occurrences.iter().zip(&l.deliverable.paths) {
        if let Placed::Member(i) = occ.placed {
            m.occurrences.push((path.clone(), l.plan.members[i]));
        }
    }
    m
}

fn lowered(path: &std::path::Path) -> Lowered {
    let prepared = prepare(CompileInput::Path(path), None, &BTreeMap::new())
        .unwrap_or_else(|d| panic!("{}: {d:?}", path.display()));
    let mut b = backend();
    lower(&prepared, &mut b, &LowerOptions::default())
        .unwrap_or_else(|d| panic!("{}: {d:?}", path.display()))
}

// Value: protects=every component and member occurrence of the lowered assemblies reproduces
// datum's own build at the default point (parts in their own frame, members at their solved
// poses — nested, copies, purchased hardware, a panel nut, glued frames); fails_when=a pose,
// a sub-assembly level or a copy's component drifts from datum's placement; why_new=the
// assembly lowering's geometric check; seam=the replay (OCCT); no_claim=real Fusion (the
// acceptance runs)
#[test]
fn lowered_assemblies_reproduce_datum_at_the_default_point() {
    let cases = [
        "examples/sub_assembly.datum",
        "examples/bolted_assembly",
        "examples/panel_mount_nut.datum",
        "examples/glued_assembly.datum",
        "crates/datum-param/tests/acceptance/pegboard.datum",
    ];
    let mut failures = Vec::new();
    for case in cases {
        let path = repo().join(case);
        let l = lowered(&path);
        let map = mapping(&l);
        assert!(!map.occurrences.is_empty(), "{case}");
        let mut b = backend();
        let dev = compare_with_datum(
            &l.model,
            DatumSource {
                input: CompileInput::Path(&path),
                function: None,
            },
            &map,
            &[l.model.default_point()],
            &mut b,
        );
        for d in dev {
            failures.push(format!("{case}: {d}"));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

// Value: protects=the pose warnings are exactly the poses that move — at w = 80 mm the two
// pegs leave their fixed poses (each a W0920), the base does not; fails_when=W0920 misses a
// moving pose or flags a fixed one; why_new=W0920 against datum's geometry; seam=the replay;
// no_claim=joints (a later phase)
#[test]
fn the_occurrences_that_move_are_the_ones_warned_about() {
    let path = repo().join("crates/datum-param/tests/acceptance/pegboard.datum");
    let l = lowered(&path);
    let warned: Vec<String> = l
        .diagnostics
        .iter()
        .filter(|d| d.code.as_deref() == Some("W0920"))
        .map(|d| d.message.clone())
        .collect();
    assert_eq!(warned.len(), 2, "{warned:?}");
    let mut map = mapping(&l);
    // Occurrences only, and only those of components whose geometry follows `w`: a frozen
    // body that ignores it (the base, a W0910) deviates at a moved point by design.
    map.components.clear();
    let ignores_w = |c: &datum_param::model::Component| {
        c.features.iter().any(|f| {
            matches!(&f.kind, datum_param::model::FeatureKind::Frozen(fz)
                if fz.ignores.iter().any(|p| p == "w"))
        })
    };
    map.occurrences.retain(|(p, _)| {
        let occ = l.model.occurrence(p).expect("an occurrence");
        !ignores_w(&l.model.components[occ.component.0])
    });
    assert!(map.occurrences.len() >= 2, "at least the two pegs");
    let mut moved = l.model.default_point();
    moved.insert("w".into(), Quantity::mm(80.0));
    let mut b = backend();
    let dev = compare_with_datum(
        &l.model,
        DatumSource {
            input: CompileInput::Path(&path),
            function: None,
        },
        &map,
        &[moved],
        &mut b,
    );
    let mut sites: Vec<String> = dev
        .iter()
        .map(|d| match d {
            Deviation::Differs { site, .. } | Deviation::Failed { site, .. } => site.clone(),
        })
        .collect();
    sites.dedup();
    assert_eq!(sites, ["occurrence p1", "occurrence p2"], "{dev:#?}");
    assert!(warned[0].contains("`p1`") && warned[1].contains("`p2`"));
}
