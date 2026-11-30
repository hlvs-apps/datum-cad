//! The neutral model: building, validation, ranges, evaluation.

use std::collections::BTreeMap;

use super::*;

fn mm(v: f64) -> Quantity {
    Quantity::mm(v)
}

/// A plate `w × d × t` with a derived `t`, a pocket at `(w / 2, d / 2)`, a guard.
fn plate() -> ParamModel {
    let mut b = ModelBuilder::new("plate");
    b.param("w", mm(60.0)).unwrap();
    b.param("d", mm(40.0)).unwrap();
    b.derived("t", "w / 10 + 2mm").unwrap();
    b.guard("d", CmpOp::Lt, "w").unwrap();
    b.guard("w", CmpOp::Le, "200mm").unwrap();
    b.guard("w", CmpOp::Gt, "10mm").unwrap();
    b.guard("w", CmpOp::Ge, "5mm").unwrap();
    let c = b.component("plate", ComponentRole::Made);
    let body = b.body(c, "plate");
    let corner = b.p2("0mm", "0mm").unwrap();
    let (width, height) = (b.e("w").unwrap(), b.e("d").unwrap());
    let sk = b.sketch(
        c,
        "outline",
        SketchPlane::Base(BasePlane::XY),
        vec![Curve::Rect {
            corner,
            width,
            height,
        }],
    );
    let distance = b.e("t").unwrap();
    b.feature(
        c,
        "extrude",
        FeatureKind::Extrude {
            profile: sk,
            distance,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(body),
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(None, "plate", c, id);
    b.finish().unwrap()
}

#[test]
fn evaluate_reproduces_the_defaults_and_follows_a_change() {
    let m = plate();
    let at_default = m.evaluate(&BTreeMap::new());
    assert!(at_default.is_valid(), "{:?}", at_default.issues);
    assert_eq!(at_default.params["t"], mm(8.0));
    assert_eq!(
        at_default.number("plate/extrude", "distance"),
        Some(mm(8.0))
    );
    assert_eq!(
        at_default.number("plate/outline", "curves[0].width"),
        Some(mm(60.0))
    );
    assert_eq!(
        at_default.number("occurrence plate", "translation.x"),
        Some(mm(0.0))
    );
    let moved = m.evaluate(&[("w".to_string(), mm(100.0))].into_iter().collect());
    assert!(moved.is_valid());
    assert_eq!(moved.params["t"], mm(12.0));
    assert_eq!(moved.number("plate/extrude", "distance"), Some(mm(12.0)));
    // Every number is listed, in walk order.
    let all: Vec<String> = moved.numbers().map(|(s, _)| s).collect();
    assert_eq!(all[0], "plate/outline:curves[0].corner.u");
    assert!(all.contains(&"plate/extrude:distance".to_string()));
}

#[test]
fn guards_report_a_point_outside_the_described_region() {
    let m = plate();
    let ev = m.evaluate(&[("d".to_string(), mm(70.0))].into_iter().collect());
    assert_eq!(ev.guards[0], GuardStatus::Violated);
    assert!(ev.guards[1..].iter().all(|g| *g == GuardStatus::Holds));
    assert!(!ev.is_valid());
}

#[test]
fn a_point_may_set_only_free_parameters() {
    let m = plate();
    let ev = m.evaluate(
        &[("t".to_string(), mm(9.0)), ("zz".to_string(), mm(1.0))]
            .into_iter()
            .collect(),
    );
    let sites: Vec<&str> = ev.issues.iter().map(|i| i.site.as_str()).collect();
    assert_eq!(sites, vec!["point t", "point zz"]);
    // The derived value is still computed from its drivers.
    assert_eq!(ev.params["t"], mm(8.0));
}

#[test]
fn ranges_come_from_constant_guards_and_keep_the_tightest_bound() {
    let m = plate();
    let w = m.param("w").unwrap();
    let min = w.range.min.unwrap();
    let max = w.range.max.unwrap();
    // `w > 10mm` is tighter than `w >= 5mm`.
    assert_eq!((min.value, min.inclusive), (mm(10.0), false));
    assert_eq!((max.value, max.inclusive), (mm(200.0), true));
    // `d < w` relates two parameters: a guard, no range.
    assert_eq!(m.param("d").unwrap().range, ParamRange::default());
}

#[test]
fn validation_rejects_broken_references_dimensions_and_order() {
    let mut b = ModelBuilder::new("bad");
    b.param("w", mm(10.0)).unwrap();
    b.param("a", Quantity::rad(0.5)).unwrap();
    let c = b.component("bad", ComponentRole::Made);
    let body = b.body(c, "bad");
    let tool = b.body(c, "tool");
    let (w, a) = (b.e("w").unwrap(), b.e("a").unwrap());
    // An extrude whose profile is no earlier sketch and whose distance is an angle.
    b.feature(
        c,
        "extrude",
        FeatureKind::Extrude {
            profile: FeatureId(5),
            distance: a,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(body),
        },
    );
    // A fillet of a slot no feature made.
    b.feature(
        c,
        "fillet",
        FeatureKind::Fillet {
            body: tool,
            edges: EdgeSelection::All,
            radius: w,
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(None, "bad", c, id);
    let errs = match b.finish() {
        Err(BuildError::Invalid(e)) => e,
        other => panic!("{other:?}"),
    };
    let msgs: Vec<String> = errs.iter().map(|e| e.to_string()).collect();
    assert!(
        msgs.iter()
            .any(|m| m.contains("bad/extrude.distance: must be a Length")),
        "{msgs:?}"
    );
    assert!(
        msgs.iter().any(|m| m.contains("not an earlier one")),
        "{msgs:?}"
    );
    assert!(
        msgs.iter().any(|m| m.contains("used before it is made")),
        "{msgs:?}"
    );
}

#[test]
fn a_component_may_not_contain_itself() {
    let mut b = ModelBuilder::new("loop");
    let a = b.component("a", ComponentRole::Made);
    let c = b.component("b", ComponentRole::Made);
    let id = b.identity().unwrap();
    b.occurrence(Some(a), "x", c, id);
    b.occurrence(Some(c), "y", a, id);
    b.occurrence(None, "top", a, id);
    match b.finish() {
        Err(BuildError::Invalid(e)) => {
            assert!(e.iter().any(|e| e.message == "contains itself"), "{e:?}")
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn occurrences_walk_depth_first_with_member_paths() {
    let mut b = ModelBuilder::new("asm");
    let plate = b.component("plate", ComponentRole::Made);
    let br = b.component("bracket", ComponentRole::Made);
    let screw = b.component(
        "screw",
        ComponentRole::Purchased {
            designation: "ISO 4762 M3x10".to_string(),
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(Some(br), "a", plate, id);
    b.occurrence(Some(br), "b", plate, id);
    b.occurrence(None, "br", br, id);
    b.occurrence(None, "s", screw, id);
    let m = b.finish().unwrap();
    let names: Vec<(Vec<usize>, String)> = walk_occurrences(&m, MAX_OCCURRENCES)
        .into_iter()
        .map(|(p, n, _)| (p.0, n))
        .collect();
    assert_eq!(
        names,
        vec![
            (vec![0], "br".to_string()),
            (vec![0, 0], "br/a".to_string()),
            (vec![0, 1], "br/b".to_string()),
            (vec![1], "s".to_string()),
        ]
    );
    assert_eq!(
        m.occurrence(&OccPath(vec![0, 1])).map(|o| o.component),
        Some(plate)
    );
}

#[test]
fn the_expression_parser_builds_the_tree_it_reads() {
    let mut b = ModelBuilder::new("p");
    b.param("w", mm(10.0)).unwrap();
    b.param("a", Quantity::rad(0.5)).unwrap();
    let e = b
        .e("-(w + 2mm) * cos(a) / 4 + max(w, 3cm) - -1.5mm")
        .unwrap();
    let m = b.model();
    assert_eq!(
        m.arena.display(e),
        "-(w + 2mm) * cos(a) / 4 + max(w, 30mm) - -1.5mm"
    );
    let v = m.arena.value(e).unwrap().value;
    assert!((v - (-(12.0) * 0.5f64.cos() / 4.0 + 30.0 + 1.5)).abs() < 1e-12);
    let mut b2 = b.clone();
    assert!(matches!(b2.e("w +"), Err(BuildError::Parse { .. })));
    assert!(matches!(b2.e("zz * 2"), Err(BuildError::Unknown(_))));
    assert!(matches!(b2.e("3 parsecs"), Err(BuildError::Parse { .. })));
    assert!(matches!(b2.e("w / (w - 10mm)"), Err(BuildError::Expr(_))));
}
