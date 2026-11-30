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

use datum_core::geom::GeometryBackend;
use datum_core::ir::ShapeKind;
use datum_core::param::compile_parametric;
use datum_core::pipeline::CompileInput;
use datum_occt::OcctBackend;
use datum_param::model::*;
use datum_param::replay::{
    check_against_datum, deviations, measure, replay, Comparison, DatumMapping, DatumSource,
    Deviation, Measures, ReplayError, Replayed,
};
use datum_param::target::Scope;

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
            ..DatumMapping::default()
        };
    }
    DatumMapping {
        components: vec![(ComponentId(0), root)],
        occurrences: vec![(OccPath(vec![0]), root)],
        ..DatumMapping::default()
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

macro_rules! golden {
    ($($test:ident: $case:literal => $model:path;)*) => {$(
        #[test]
        fn $test() {
            assert_reproduces($case, &$model(), &models::changes($case));
        }
    )*};
}

golden! {
    the_probe_reproduces_datum: "probe" => models::probe;
    the_probe_as_primitives_reproduces_datum: "probe_primitives" => models::probe_primitives;
    the_revolve_reproduces_datum: "revolve" => models::revolve;
    the_shell_reproduces_datum: "shell" => models::shell;
    the_bolt_circle_feature_pattern_reproduces_datum: "bolt_circle" => models::bolt_circle;
    the_pegs_body_pattern_reproduces_datum: "pegs" => models::pegs;
    the_box_with_derived_parameters_reproduces_datum: "derived" => models::derived;
    the_pegboard_assembly_reproduces_datum: "pegboard" => models::pegboard;
    a_frozen_body_replays_through_build_brep: "frozen_join" => models::frozen_join;
}

/// The golden list is complete: every case of `models::cases()` is checked here.
#[test]
fn every_golden_case_is_replayed() {
    let checked = [
        "probe",
        "probe_primitives",
        "revolve",
        "shell",
        "bolt_circle",
        "pegs",
        "derived",
        "pegboard",
        "frozen_join",
        // Their own tests below:
        "pegboard_peg",
        "sweep",
        "loft",
        "nested",
    ];
    for (name, ..) in models::cases() {
        assert!(
            checked.contains(&name),
            "golden case `{name}` has no replay check"
        );
    }
}

/// `Scope::Component`: the peg alone, in its own frame, at both points — datum's peg.
#[test]
fn a_single_component_replays_alone_like_datums_part() {
    let model = models::pegboard();
    let path = source_of("pegboard_peg");
    let map = mapping("pegboard_peg", &path);
    let peg = map.components[1].1;
    for changes in [Vec::new(), models::changes("pegboard")] {
        let p = point(&changes);
        let mut b = backend();
        let r = replay(&model, &p, &Scope::Component(ComponentId(1)), &mut b).expect("replays");
        assert_eq!(r.components.len(), 1);
        assert_eq!(r.components[0].name, "peg");
        assert!(r.occurrences.is_empty());
        let pc = compile_parametric(CompileInput::Path(&path), None, &p);
        let design = pc.design.expect("compiles");
        let (d, _) = datum_core::geom::lower_shape_to(&design, &mut b, peg).expect("lowers");
        let dm = measure(&mut b, d).unwrap();
        let rm = measure(&mut b, r.components[0].shape.unwrap()).unwrap();
        assert!(dm.max_difference(&rm) <= 1e-6, "{dm:?} vs {rm:?}");
    }
}

/// datum's `circle_profile(d)` as the model would have to carry it to reproduce datum:
/// the `PROFILE_ARC_SEGMENTS`-gon datum discretizes it to, its vertices expressions over
/// `d` (the same `d / 2 · cos θᵢ` datum computes).
fn faceted_circle(b: &mut ModelBuilder, d: &str) -> Curve {
    let n = datum_core::geom::PROFILE_ARC_SEGMENTS;
    let r = b.e(&format!("{d} / 2")).unwrap();
    let vertices = (0..n)
        .map(|i| {
            let theta = std::f64::consts::TAU * (i as f64) / (n as f64);
            let c = b.c(Quantity::ratio(theta.cos())).unwrap();
            let s = b.c(Quantity::ratio(theta.sin())).unwrap();
            P2 {
                u: b.arena().mul(r, c).unwrap(),
                v: b.arena().mul(r, s).unwrap(),
            }
        })
        .collect();
    Curve::Polygon { vertices }
}

/// The sweep golden model with the section as datum's 64-gon on `XY` — the plane normal
/// to the arc path at its start.
fn sweep64() -> ParamModel {
    let mut b = ModelBuilder::new("elbow");
    b.param("pipe_d", models::mm(6.0)).unwrap();
    b.param("bend_r", models::mm(30.0)).unwrap();
    b.param("bend", models::deg(90.0)).unwrap();
    let c = b.component("elbow", ComponentRole::Made);
    let body = b.body(c, "elbow");
    let start = b.p2("0mm", "0mm").unwrap();
    let mid = b
        .p2("bend_r - bend_r * cos(bend / 2)", "bend_r * sin(bend / 2)")
        .unwrap();
    let to = b
        .p2("bend_r - bend_r * cos(bend)", "bend_r * sin(bend)")
        .unwrap();
    let path = b.sketch(
        c,
        "path",
        SketchPlane::Base(BasePlane::XZ),
        vec![Curve::Chain {
            start,
            segments: vec![Segment::Arc {
                mid,
                to,
                radius: None,
            }],
        }],
    );
    let section = faceted_circle(&mut b, "pipe_d");
    let prof = b.sketch(
        c,
        "section",
        SketchPlane::Base(BasePlane::XY),
        vec![section],
    );
    b.feature(
        c,
        "sweep",
        FeatureKind::Sweep {
            profile: prof,
            path,
            op: BodyOp::New(body),
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(None, "elbow", c, id);
    b.finish().unwrap()
}

/// The loft golden model with the top section as datum's 64-gon.
fn loft64() -> ParamModel {
    let mut b = ModelBuilder::new("transition");
    for (n, v) in [("lw", 40.0), ("lh", 20.0), ("ld", 15.0), ("loft_h", 30.0)] {
        b.param(n, models::mm(v)).unwrap();
    }
    let c = b.component("transition", ComponentRole::Made);
    let body = b.body(c, "transition");
    let r = rect(&mut b, "-lw / 2", "-lh / 2", "lw", "lh");
    let s0 = b.sketch(c, "bottom", SketchPlane::Base(BasePlane::XY), vec![r]);
    let distance = b.e("loft_h").unwrap();
    let top = faceted_circle(&mut b, "ld");
    let s1 = b.sketch(
        c,
        "top",
        SketchPlane::Offset {
            base: BasePlane::XY,
            distance,
        },
        vec![top],
    );
    b.feature(
        c,
        "loft",
        FeatureKind::Loft {
            sections: vec![s0, s1],
            op: BodyOp::New(body),
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(None, "transition", c, id);
    b.finish().unwrap()
}

/// The known Fusion deviations (sweep +0.16 %, loft +1.9 %) are NOT kernel differences:
/// replayed through the SAME kernel datum built them on, the golden models (exact
/// circles) deviate from datum like Fusion did, while the same models with datum's 64-gon
/// section reproduce datum exactly. datum's `circle_profile` is a
/// `PROFILE_ARC_SEGMENTS`-gon; the model's `Circle` is an exact circle.
#[test]
fn datums_faceted_circle_is_the_sweep_and_loft_deviation() {
    // The faceted sections reproduce datum, at both points.
    assert_reproduces("sweep64", &sweep64(), &models::changes("sweep"));
    assert_reproduces("loft64", &loft64(), &models::changes("loft"));
    // The exact circles: the sweep's volume is the section-area ratio exactly (Pappus,
    // the same spine): circle / 64-gon = π / (32 · sin(π / 32)) = 1.0016084…
    let n = datum_core::geom::PROFILE_ARC_SEGMENTS as f64;
    let ratio = std::f64::consts::PI / (n / 2.0 * (std::f64::consts::TAU / n).sin());
    for c in check("sweep", &models::sweep(), &models::changes("sweep")) {
        let (d, r) = c.outcome.expect("compared");
        let got = r.volume / d.volume;
        assert!(
            (got - ratio).abs() < 1e-6,
            "{}: volume ratio {got} vs the section-area ratio {ratio}",
            c.site
        );
    }
    for c in check("loft", &models::loft(), &models::changes("loft")) {
        let (d, r) = c.outcome.expect("compared");
        let dv = (r.volume - d.volume) / d.volume;
        assert!(
            dv > 1e-3,
            "{}: the exact-circle loft deviates ({dv})",
            c.site
        );
    }
}

/// The golden-only nested assembly (no datum source): the occurrence tree, the composed
/// poses and the placed bodies.
#[test]
fn the_nested_assembly_replays_its_tree() {
    let model = models::nested();
    let mut b = backend();
    let r: Replayed = replay(&model, &BTreeMap::new(), &Scope::Assembly, &mut b).unwrap();
    let names: Vec<&str> = r.occurrences.iter().map(|o| o.name.as_str()).collect();
    assert_eq!(names, ["br", "br/a", "br/b", "cover", "s1", "s2"]);
    // A sub-assembly and the marked screws have no body; plates and the lid do.
    let placed: Vec<bool> = r.occurrences.iter().map(|o| o.placed.is_some()).collect();
    assert_eq!(placed, [false, true, true, true, false, false]);
    let pi = std::f64::consts::PI;
    let plate = pi * 6.0 * (20.0 * 20.0 - 4.0 * 4.0);
    for (name, z0, volume) in [
        ("br/a", 0.0, plate),
        ("br/b", 6.0, plate),
        ("cover", 12.0, pi * 400.0 * 6.0),
    ] {
        let o = r.occurrence_named(name).unwrap();
        let m = measure(&mut b, o.placed.unwrap()).unwrap();
        assert!(close(m.volume, volume), "{name}: {m:?}");
        assert!(
            close(m.bbox_min[2], z0) && close(m.bbox_max[2], z0 + 6.0),
            "{name}: {m:?}"
        );
    }
    // The screw s1's basis turns it upside down (z → −z) at 3 · plate_h.
    let s1 = r.occurrence_named("s1").unwrap();
    assert_eq!(s1.pose.rot[2][2], -1.0);
    assert_eq!(s1.pose.trans, [0.0, 0.0, 18.0]);
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * (1.0 + a.abs().max(b.abs()))
}

fn assert_box(m: &Measures, lo: [f64; 3], hi: [f64; 3]) {
    for i in 0..3 {
        assert!(
            close(m.bbox_min[i], lo[i]) && close(m.bbox_max[i], hi[i]),
            "box {:?}..{:?}, want {lo:?}..{hi:?}",
            m.bbox_min,
            m.bbox_max
        );
    }
}

/// One component built by `f` (a parameter `w` = 10 mm), replayed at the default.
fn one_part(f: impl FnOnce(&mut ModelBuilder, ComponentId, BodyId)) -> (OcctBackend, Replayed) {
    let mut b = ModelBuilder::new("t");
    b.param("w", models::mm(10.0)).unwrap();
    let c = b.component("t", ComponentRole::Made);
    let body = b.body(c, "t");
    f(&mut b, c, body);
    let model = b.finish().unwrap();
    let mut k = backend();
    let r = replay(&model, &BTreeMap::new(), &Scope::Assembly, &mut k).expect("replays");
    (k, r)
}

fn rect(b: &mut ModelBuilder, u: &str, v: &str, w: &str, h: &str) -> Curve {
    Curve::Rect {
        corner: b.p2(u, v).unwrap(),
        width: b.e(w).unwrap(),
        height: b.e(h).unwrap(),
    }
}

fn shape_measures(k: &mut OcctBackend, r: &Replayed) -> Measures {
    measure(k, r.components[0].shape.unwrap()).unwrap()
}

/// An extrude of `profile` by `d` in `direction` into `body`.
fn extrude(
    b: &mut ModelBuilder,
    d: &str,
    positive: bool,
    sk: FeatureId,
    body: BodyId,
) -> FeatureKind {
    FeatureKind::Extrude {
        profile: sk,
        distance: b.e(d).unwrap(),
        direction: if positive {
            ExtentDirection::Positive
        } else {
            ExtentDirection::Negative
        },
        op: BodyOp::New(body),
    }
}

/// The frame conventions of MODEL.md §2, measured: a plane's `(u, v)` and normal, an
/// extrude's direction, a revolve's sense and start half-plane, a profile's hole loops.
#[test]
fn sketch_planes_extrudes_and_revolves_follow_the_model_conventions() {
    let quarter = Quantity::rad(std::f64::consts::FRAC_PI_2);
    // XZ: u = X, v = Z, normal −Y — a positive extrude goes to −Y.
    let (mut k, r) = one_part(|b, c, body| {
        let r = rect(b, "0mm", "0mm", "w", "5mm");
        let sk = b.sketch(c, "s", SketchPlane::Base(BasePlane::XZ), vec![r]);
        let e = extrude(b, "3mm", true, sk, body);
        b.feature(c, "e", e);
    });
    assert_box(
        &shape_measures(&mut k, &r),
        [0.0, -3.0, 0.0],
        [10.0, 0.0, 5.0],
    );
    // YZ offset by 2: u = Y, v = Z, normal +X — a negative extrude goes back along −X.
    let (mut k, r) = one_part(|b, c, body| {
        let r = rect(b, "0mm", "0mm", "w", "5mm");
        let distance = b.e("2mm").unwrap();
        let plane = SketchPlane::Offset {
            base: BasePlane::YZ,
            distance,
        };
        let sk = b.sketch(c, "s", plane, vec![r]);
        let e = extrude(b, "3mm", false, sk, body);
        b.feature(c, "e", e);
    });
    assert_box(
        &shape_measures(&mut k, &r),
        [-1.0, 0.0, 0.0],
        [2.0, 10.0, 5.0],
    );
    // XY turned 90° about X: u = X, v = +Z, normal −Y.
    let (mut k, r) = one_part(|b, c, body| {
        let r = rect(b, "0mm", "0mm", "w", "5mm");
        let angle = b.c(quarter).unwrap();
        let plane = SketchPlane::Angled {
            base: BasePlane::XY,
            axis: Axis::X,
            angle,
        };
        let sk = b.sketch(c, "s", plane, vec![r]);
        let e = extrude(b, "3mm", true, sk, body);
        b.feature(c, "e", e);
    });
    assert_box(
        &shape_measures(&mut k, &r),
        [0.0, -3.0, 0.0],
        [10.0, 0.0, 5.0],
    );
    // A section on the −X side of Z, a quarter turn: CCW about +Z from −X → x, y ≤ 0.
    let (mut k, r) = one_part(|b, c, body| {
        let r = rect(b, "-18mm", "0mm", "8mm", "6mm");
        let sk = b.sketch(c, "s", SketchPlane::Base(BasePlane::XZ), vec![r]);
        let angle = b.c(quarter).unwrap();
        let rev = FeatureKind::Revolve {
            profile: sk,
            axis: Axis::Z,
            angle,
            op: BodyOp::New(body),
        };
        b.feature(c, "r", rev);
    });
    let m = shape_measures(&mut k, &r);
    assert_box(&m, [-18.0, -18.0, 0.0], [0.0, 0.0, 6.0]);
    let quarter_ring = std::f64::consts::FRAC_PI_4 * (18.0 * 18.0 - 10.0 * 10.0) * 6.0;
    assert!(close(m.volume, quarter_ring), "{}", m.volume);
    // On XY about +X, a quarter turn right-handed: +Y turns toward +Z.
    let (mut k, r) = one_part(|b, c, body| {
        let r = rect(b, "0mm", "10mm", "6mm", "8mm");
        let sk = b.sketch(c, "s", SketchPlane::Base(BasePlane::XY), vec![r]);
        let angle = b.c(quarter).unwrap();
        let rev = FeatureKind::Revolve {
            profile: sk,
            axis: Axis::X,
            angle,
            op: BodyOp::New(body),
        };
        b.feature(c, "r", rev);
    });
    assert_box(
        &shape_measures(&mut k, &r),
        [0.0, 0.0, 0.0],
        [6.0, 18.0, 18.0],
    );
    // A profile with a hole loop: the region (outer minus hole) is extruded.
    let (mut k, r) = one_part(|b, c, body| {
        let outer = rect(b, "0mm", "0mm", "w", "w");
        let hole = Curve::Circle {
            center: b.p2("5mm", "5mm").unwrap(),
            diameter: b.e("4mm").unwrap(),
        };
        let sk = b.sketch(c, "s", SketchPlane::Base(BasePlane::XY), vec![outer, hole]);
        let e = extrude(b, "2mm", true, sk, body);
        b.feature(c, "e", e);
    });
    let m = shape_measures(&mut k, &r);
    let want = (100.0 - std::f64::consts::PI * 4.0) * 2.0;
    assert!(close(m.volume, want), "{} vs {want}", m.volume);
}

/// The hole kinds of MODEL.md §2 (`Hole`), measured against their closed-form volumes in
/// a 40 × 40 × 10 plate: a blind Ø6 × 5 hole with a 118° drill point, a through Ø6 with a
/// Ø10 × 3 counterbore, a through Ø6 with a Ø10 90° countersink (2 mm deep).
#[test]
fn holes_cut_their_kind() {
    let pi = std::f64::consts::PI;
    let plate = 40.0 * 40.0 * 10.0;
    let th = 3.0 / 59.0_f64.to_radians().tan();
    let cases = [
        ("blind", pi * 9.0 * 5.0 + pi * 9.0 * th / 3.0),
        ("counterbore", pi * 9.0 * 10.0 + pi * (25.0 - 9.0) * 3.0),
        (
            "countersink",
            pi * 9.0 * 10.0 + pi * 2.0 / 3.0 * (25.0 + 15.0 + 9.0) - pi * 9.0 * 2.0,
        ),
    ];
    for (tag, removed) in cases {
        let (mut k, r) = one_part(|b, c, body| {
            let shape = Primitive::Box {
                x: b.e("40mm").unwrap(),
                y: b.e("40mm").unwrap(),
                z: b.e("w").unwrap(),
            };
            b.feature(c, "plate", FeatureKind::Primitive { shape, body });
            let (extent, kind, tip_angle) = match tag {
                "blind" => (
                    HoleExtent::Blind(b.e("5mm").unwrap()),
                    HoleKind::Simple,
                    Some(b.e("118deg").unwrap()),
                ),
                "counterbore" => (
                    HoleExtent::Through,
                    HoleKind::Counterbore {
                        diameter: b.e("10mm").unwrap(),
                        depth: b.e("3mm").unwrap(),
                    },
                    None,
                ),
                _ => (
                    HoleExtent::Through,
                    HoleKind::Countersink {
                        diameter: b.e("10mm").unwrap(),
                        angle: b.e("90deg").unwrap(),
                    },
                    None,
                ),
            };
            let plane = SketchPlane::Offset {
                base: BasePlane::XY,
                distance: b.e("w").unwrap(),
            };
            let hole = Hole {
                body,
                plane,
                at: b.p2("20mm", "20mm").unwrap(),
                diameter: b.e("6mm").unwrap(),
                extent,
                kind,
                tip_angle,
            };
            b.feature(c, "hole", FeatureKind::Hole(hole));
        });
        let m = shape_measures(&mut k, &r);
        let want = plate - removed;
        assert!(close(m.volume, want), "{tag}: {} vs {want}", m.volume);
        assert_box(&m, [0.0; 3], [40.0, 40.0, 10.0]);
    }
}

fn block(b: &mut ModelBuilder, x: &str, y: &str, z: &str) -> Primitive {
    Primitive::Box {
        x: b.e(x).unwrap(),
        y: b.e(y).unwrap(),
        z: b.e(z).unwrap(),
    }
}

/// A pipe along a quarter arc on XY — start at the origin heading +X, centre (0, 30): the
/// replay moves datum's canonical `arc_path` frame (start tangent +Z) onto the path's start.
#[test]
fn a_sweep_follows_its_arc_on_any_plane() {
    let (mut k, r) = one_part(|b, c, body| {
        let start = b.p2("0mm", "0mm").unwrap();
        let mid = b
            .p2("30mm * sin(45deg)", "30mm - 30mm * cos(45deg)")
            .unwrap();
        let to = b.p2("30mm", "30mm").unwrap();
        let path = b.sketch(
            c,
            "path",
            SketchPlane::Base(BasePlane::XY),
            vec![Curve::Chain {
                start,
                segments: vec![Segment::Arc {
                    mid,
                    to,
                    radius: None,
                }],
            }],
        );
        let section = Curve::Circle {
            center: b.p2("0mm", "0mm").unwrap(),
            diameter: b.e("6mm").unwrap(),
        };
        let prof = b.sketch(c, "section", SketchPlane::PathStart { path }, vec![section]);
        let sweep = FeatureKind::Sweep {
            profile: prof,
            path,
            op: BodyOp::New(body),
        };
        b.feature(c, "sweep", sweep);
    });
    let m = shape_measures(&mut k, &r);
    let pi = std::f64::consts::PI;
    assert!(close(m.volume, pi * 9.0 * 30.0 * pi / 2.0), "{}", m.volume);
    assert_box(&m, [0.0, -3.0, -3.0], [33.0, 30.0, 3.0]);
}

/// Moves, mirrors, intersections, all-edge rounds and patterns (a body pattern about X
/// over less than a full turn, a feature pattern of a JOIN).
#[test]
fn moves_mirrors_combines_rounds_and_patterns_follow_the_model() {
    // A box turned a quarter about +Z (to x ≤ 0), then mirrored across X = 0 (back to +X).
    let (mut k, r) = one_part(|b, c, body| {
        let shape = block(b, "w", "2mm", "3mm");
        b.feature(c, "box", FeatureKind::Primitive { shape, body });
        let motion = Motion::Rotate {
            axis: b.v3("0", "0", "1").unwrap(),
            angle: b.e("90deg").unwrap(),
        };
        b.feature(
            c,
            "turn",
            FeatureKind::Move {
                bodies: vec![body],
                motion,
            },
        );
        let normal = b.v3("1", "0", "0").unwrap();
        b.feature(c, "mirror", FeatureKind::Mirror { body, normal });
    });
    assert_box(
        &shape_measures(&mut k, &r),
        [0.0, 0.0, 0.0],
        [2.0, 10.0, 3.0],
    );
    // Intersect two boxes (the tool consumed), then chamfer every edge.
    let (mut k, r) = one_part(|b, c, body| {
        let shape = block(b, "w", "w", "w");
        b.feature(c, "a", FeatureKind::Primitive { shape, body });
        let tool = b.body(c, "tool");
        let shape = block(b, "w", "w", "w");
        b.feature(c, "b", FeatureKind::Primitive { shape, body: tool });
        let offset = b.v3("5mm", "5mm", "5mm").unwrap();
        let motion = Motion::Translate { offset };
        b.feature(
            c,
            "shift",
            FeatureKind::Move {
                bodies: vec![tool],
                motion,
            },
        );
        let common = FeatureKind::Combine {
            target: body,
            tools: vec![tool],
            op: CombineOp::Intersect,
            keep_tools: false,
        };
        b.feature(c, "common", common);
        let distance = b.e("0.5mm").unwrap();
        let edges = EdgeSelection::All;
        b.feature(
            c,
            "bevel",
            FeatureKind::Chamfer {
                body,
                edges,
                distance,
            },
        );
    });
    let m = shape_measures(&mut k, &r);
    assert_box(&m, [5.0; 3], [10.0; 3]);
    // The common cube 5 × 5 × 5, every edge bevelled: what the kernel makes of that cube.
    let cube = k.box3(5.0, 5.0, 5.0).unwrap();
    let want = k.chamfer(cube, 0.5).unwrap();
    let want = measure(&mut k, want).unwrap().volume;
    assert!(
        close(m.volume, want) && want < 125.0,
        "{} vs {want}",
        m.volume
    );
    assert_eq!(r.components[0].bodies.len(), 1, "the tool was consumed");
    // Three copies of a spoke along +Y about +X over a half turn: at 0°, 60°, 120°.
    let (mut k, r) = one_part(|b, c, body| {
        let shape = block(b, "1mm", "w", "1mm");
        b.feature(c, "spoke", FeatureKind::Primitive { shape, body });
        let layout = PatternLayout::Circular {
            axis: Axis::X,
            count: b.e("3").unwrap(),
            angle: b.e("180deg").unwrap(),
        };
        b.feature(
            c,
            "fan",
            FeatureKind::Pattern {
                of: PatternOf::Bodies(body),
                layout,
            },
        );
    });
    assert_eq!(r.components[0].bodies[0].handles.len(), 3);
    let m = shape_measures(&mut k, &r);
    assert!(close(m.volume, 30.0), "{}", m.volume);
    // Right-handed about +X, (y, z) ↦ (y cos θ − z sin θ, y sin θ + z cos θ): the 120°
    // copy reaches y = 10 cos 120° − sin 120° and z = cos 120°, the 60° copy
    // z = 10 sin 60° + cos 60°; no copy at 180°.
    let (s60, c60) = 60.0_f64.to_radians().sin_cos();
    let (s120, c120) = 120.0_f64.to_radians().sin_cos();
    assert_box(
        &m,
        [0.0, 10.0 * c120 - s120, c120],
        [1.0, 10.0, 10.0 * s60 + c60],
    );
    // A feature pattern of a JOIN: four bosses joined along +X.
    let (mut k, r) = one_part(|b, c, body| {
        let shape = block(b, "40mm", "w", "2mm");
        b.feature(c, "plate", FeatureKind::Primitive { shape, body });
        let plane = SketchPlane::Offset {
            base: BasePlane::XY,
            distance: b.e("2mm").unwrap(),
        };
        let boss = Curve::Circle {
            center: b.p2("5mm", "5mm").unwrap(),
            diameter: b.e("4mm").unwrap(),
        };
        let sk = b.sketch(c, "boss", plane, vec![boss]);
        let up = FeatureKind::Extrude {
            profile: sk,
            distance: b.e("3mm").unwrap(),
            direction: ExtentDirection::Positive,
            op: BodyOp::Join(body),
        };
        let up = b.feature(c, "boss up", up);
        let layout = PatternLayout::Linear {
            direction: Axis::X,
            count: b.e("4").unwrap(),
            spacing: b.e("w").unwrap(),
        };
        b.feature(
            c,
            "row",
            FeatureKind::Pattern {
                of: PatternOf::Features(vec![up]),
                layout,
            },
        );
    });
    let m = shape_measures(&mut k, &r);
    let want = 40.0 * 10.0 * 2.0 + 4.0 * std::f64::consts::PI * 4.0 * 3.0;
    assert!(close(m.volume, want), "{} vs {want}", m.volume);
    assert_box(&m, [0.0; 3], [40.0, 10.0, 5.0]);
}

/// A violated guard is an error before anything is built; a construct the backend cannot
/// build is an error naming its feature.
#[test]
fn what_cannot_be_replayed_is_reported_not_skipped() {
    let mut k = backend();
    let bad = point(&[("hole_d", models::mm(45.0))]);
    let e = replay(&models::probe(), &bad, &Scope::Assembly, &mut k).unwrap_err();
    assert!(matches!(e, ReplayError::Guard { .. }), "{e}");
    // A shell whose key names no face of the body: the backend's no-match, named.
    let mut b = ModelBuilder::new("t");
    let c = b.component("t", ComponentRole::Made);
    let body = b.body(c, "t");
    let shape = block(&mut b, "10mm", "10mm", "10mm");
    b.feature(c, "box", FeatureKind::Primitive { shape, body });
    let open = vec![FaceKey {
        point: b.v3("5mm", "5mm", "40mm").unwrap(),
        normal: b.v3("0", "0", "1").unwrap(),
    }];
    let thickness = b.e("1mm").unwrap();
    b.feature(
        c,
        "cup",
        FeatureKind::Shell {
            body,
            open,
            thickness,
        },
    );
    let model = b.finish().unwrap();
    let e = replay(&model, &BTreeMap::new(), &Scope::Assembly, &mut k).unwrap_err();
    assert!(
        matches!(&e, ReplayError::Feature { site, construct: Construct::Shell, .. } if site == "t/cup"),
        "{e}"
    );
}
