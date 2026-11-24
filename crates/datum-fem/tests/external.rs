//! `FacetSelector::External` + `FacetClassifier` (wave W4b): the batch
//! selection path the OCCT backend uses for region solids. It must select
//! exactly what an equivalent box selector selects, fail (never select
//! nothing) without a classifier, and keep its key in the cache key.

mod common;

use common::*;
use datum_fem::*;

/// Classifies by facet-centroid x, keyed `x<=<v>` / `x>=<v>`; counts calls.
#[derive(Default)]
struct XClassifier {
    calls: Vec<(String, usize)>,
}

impl FacetClassifier for XClassifier {
    fn classify(&mut self, key: &str, facets: &[FacetGeometry]) -> Result<Vec<bool>, String> {
        self.calls.push((key.to_string(), facets.len()));
        let (op, v) = key.split_at(3);
        let v: f64 = v.parse().map_err(|e| format!("bad key {key}: {e}"))?;
        Ok(facets
            .iter()
            .map(|f| match op {
                "x<=" => f.centroid[0] <= v + 1e-6,
                "x>=" => f.centroid[0] >= v - 1e-6,
                _ => false,
            })
            .collect())
    }
}

/// Returns one flag too few.
struct Short;

impl FacetClassifier for Short {
    fn classify(&mut self, _key: &str, facets: &[FacetGeometry]) -> Result<Vec<bool>, String> {
        Ok(vec![true; facets.len().saturating_sub(1)])
    }
}

fn problem<'a>(
    g: &'a Geometry,
    c: &'a LoadCase,
    m: &'a Material,
    p: &'a PrintModel,
) -> Problem<'a> {
    Problem {
        geometry: g,
        case: c,
        material: m,
        print: p,
    }
}

fn without_timings(mut a: Analysis) -> Analysis {
    let zero = Timings {
        mesh: Default::default(),
        setup: Default::default(),
        solve: Default::default(),
        post: Default::default(),
    };
    a.coarse.timings = zero;
    a.refined.timings = zero;
    a.elapsed = Default::default();
    a
}

#[test]
fn external_selector_matches_the_equivalent_box_selector() {
    let g = box_geo(100.0, 10.0, 10.0);
    let (m, p) = (pla(), PrintModel::solid());
    let s = Settings::with_mesh_size(5.0);
    let boxed = LoadCase::new("c").fix("root", plane_x(0.0)).force(
        "tip",
        plane_x(100.0),
        [0.0, 0.0, -10.0],
    );
    let ext = LoadCase::new("c")
        .fix("root", FacetSelector::external("x<=0"))
        .force("tip", FacetSelector::external("x>=100"), [0.0, 0.0, -10.0]);
    let a = without_timings(engine().analyze(&problem(&g, &boxed, &m, &p), &s).unwrap());
    let mut cls = XClassifier::default();
    let b = without_timings(
        engine()
            .analyze_with(&problem(&g, &ext, &m, &p), &s, &mut cls)
            .unwrap(),
    );
    // Same facets ⇒ the same deck ⇒ bit-identical numbers.
    assert_eq!(a.convergence, b.convergence);
    assert_eq!(a.refined.fixtures, b.refined.fixtures);
    assert_eq!(a.refined.forces, b.refined.forces);
    // One batch call per selector and mesh level, over ALL boundary facets.
    assert_eq!(cls.calls.len(), 4, "{:?}", cls.calls);
    assert_eq!(cls.calls[0].0, "x<=0");
    assert_eq!(cls.calls[1].0, "x>=100");
    assert!(cls.calls[0].1 > 100 && cls.calls[0].1 == cls.calls[1].1);
    assert!(
        cls.calls[2].1 > cls.calls[0].1,
        "refined mesh has more facets"
    );
}

#[test]
fn external_selector_without_a_classifier_fails_never_selects_nothing() {
    let g = box_geo(100.0, 10.0, 10.0);
    let (m, p) = (pla(), PrintModel::solid());
    let c = LoadCase::new("c")
        .fix("root", FacetSelector::external("x<=0"))
        .force("tip", plane_x(100.0), [0.0, 0.0, -10.0]);
    let err = engine()
        .analyze(&problem(&g, &c, &m, &p), &Settings::with_mesh_size(5.0))
        .unwrap_err();
    match &err {
        FemError::SelectorFailed { kind, name, detail } => {
            assert_eq!(*kind, RegionKind::Fixture);
            assert_eq!(name, "root");
            assert!(detail.contains("analyze_with"), "{detail}");
        }
        other => panic!("expected SelectorFailed, got {other:?}"),
    }
    assert!(err.is_indeterminate());
    // A classifier returning the wrong number of flags is refused too.
    let err = engine()
        .analyze_with(
            &problem(&g, &c, &m, &p),
            &Settings::with_mesh_size(5.0),
            &mut Short,
        )
        .unwrap_err();
    assert!(
        matches!(&err, FemError::SelectorFailed { detail, .. } if detail.contains("flags")),
        "{err:?}"
    );
}

#[test]
fn external_selector_selecting_nothing_is_an_empty_selection() {
    let g = box_geo(100.0, 10.0, 10.0);
    let (m, p) = (pla(), PrintModel::solid());
    let c = LoadCase::new("c").fix("root", plane_x(0.0)).force(
        "air",
        FacetSelector::external("x>=150"),
        [0.0, 0.0, -10.0],
    );
    let err = engine()
        .analyze_with(
            &problem(&g, &c, &m, &p),
            &Settings::with_mesh_size(5.0),
            &mut XClassifier::default(),
        )
        .unwrap_err();
    assert_eq!(
        err,
        FemError::EmptySelection {
            kind: RegionKind::Force,
            name: "air".into()
        }
    );
}

#[test]
fn external_keys_are_part_of_the_cache_key_and_a_hit_skips_the_classifier() {
    let g = box_geo(100.0, 10.0, 10.0);
    let (m, p) = (pla(), PrintModel::solid());
    let s = Settings::with_mesh_size(5.0);
    let tools = tools();
    let mk = |root: &str| {
        LoadCase::new("c")
            .fix("root", FacetSelector::external(root))
            .force("tip", FacetSelector::external("x>=100"), [0.0, 0.0, -10.0])
    };
    let (c1, c2) = (mk("x<=0"), mk("x<=0.5"));
    let k1 = cache_key(&problem(&g, &c1, &m, &p), &s, &tools);
    let k2 = cache_key(&problem(&g, &c2, &m, &p), &s, &tools);
    assert_ne!(k1.hex, k2.hex);
    // External vs Predicate with the same key string are different selectors.
    let c3 = LoadCase::new("c")
        .fix("root", FacetSelector::predicate("x<=0", |_| true))
        .force("tip", FacetSelector::external("x>=100"), [0.0, 0.0, -10.0]);
    let k3 = cache_key(&problem(&g, &c3, &m, &p), &s, &tools);
    assert_ne!(k1.hex, k3.hex);

    let dir = work_root().join(format!("external-cache-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let eng = engine().with_cache(ResultCache::new(&dir));
    let mut cls = XClassifier::default();
    let first = eng
        .analyze_with(&problem(&g, &c1, &m, &p), &s, &mut cls)
        .unwrap();
    assert!(!first.from_cache);
    let calls = cls.calls.len();
    let second = eng
        .analyze_with(&problem(&g, &c1, &m, &p), &s, &mut cls)
        .unwrap();
    assert!(second.from_cache);
    assert_eq!(cls.calls.len(), calls, "a cache hit never classifies");
    let _ = std::fs::remove_dir_all(&dir);
}
