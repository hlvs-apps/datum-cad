//! A part with a FROZEN body brought up to date in its saved Fusion document (FUSION.md §14.3):
//! the hole of a frozen plate moves inside it, or its free-form top is mirrored in place, which
//! keeps the part's solids, volume, area and box. Nothing here talks to Fusion: the writer's
//! stamps, marks and scripts are checked, and
//! `node_runs_the_edit_and_the_update_against_a_fake_fusion` runs the scripts' own functions
//! against `tests/js/frozen_edit.mjs`, a fake of the few Fusion objects they use. It needs node
//! (22.13 or later) and is run by hand:
//!
//! ```sh
//! cargo test -p datum-param --test fusion_frozen_edit -- --ignored
//! ```

mod models;

use datum_core::geom::{
    BSplineSurface, BrepCoedge, BrepCurve, BrepDesc, BrepEdge, BrepFace, BrepFrame, BrepLoop,
    BrepSurface, BrepVertex,
};
use datum_param::model::*;
use datum_param::target::{EmitOptions, Scope};
use datum_param::targets::fusion::stages::mark_hashes;
use datum_param::targets::fusion::writer::{DocumentCalls, DocumentWriter, Stamps};
use datum_param::targets::fusion::{brep, documents, sync};
use models::mm;

/// The plate 60 x 40 x 5 with a through hole of radius 3 at `(x, y)`, as OpenCascade describes
/// one: the caps' inner loops and a wall of two circles and a seam.
fn plate_with_hole(x: f64, y: f64) -> BrepDesc {
    let mut d = models::box_desc([0.0; 3], [60.0, 40.0, 5.0]);
    let co = |edge, reversed| BrepCoedge {
        edge,
        reversed,
        pcurve: None,
    };
    let frame = |z| BrepFrame {
        origin: [x, y, z],
        x: [1.0, 0.0, 0.0],
        y: [0.0, 1.0, 0.0],
        z: [0.0, 0.0, 1.0],
    };
    let edge = |curve, range, start, end| BrepEdge {
        curve: Some(curve),
        range,
        start,
        end,
        tolerance: 1e-7,
    };
    for z in [0.0, 5.0] {
        let v = d.vertices.len();
        d.vertices.push(BrepVertex {
            point: [x + 3.0, y, z],
            tolerance: 1e-7,
        });
        let circle = BrepCurve::Circle {
            frame: frame(z),
            radius: 3.0,
        };
        d.edges
            .push(edge(circle, [0.0, std::f64::consts::TAU], v, v));
    }
    let seam = BrepCurve::Line {
        origin: [x + 3.0, y, 0.0],
        dir: [0.0, 0.0, 1.0],
    };
    d.edges.push(edge(seam, [0.0, 5.0], 8, 9));
    let (bottom, top, seam) = (12, 13, 14);
    d.faces[0].loops.push(BrepLoop {
        coedges: vec![co(bottom, false)],
    });
    d.faces[1].loops.push(BrepLoop {
        coedges: vec![co(top, true)],
    });
    d.shells[0].faces.push(d.faces.len());
    d.faces.push(BrepFace {
        surface: BrepSurface::Cylinder {
            frame: frame(0.0),
            radius: 3.0,
        },
        reversed: true,
        loops: vec![BrepLoop {
            coedges: vec![
                co(top, false),
                co(seam, true),
                co(bottom, true),
                co(seam, false),
            ],
        }],
        tolerance: 1e-7,
    });
    d.validate().expect("the plate");
    d
}

/// The plate without a hole, its top one Bezier patch on the same four edges: a crest `height` mm
/// high on one side of its middle, a trough as deep on the other. `-height` is its mirror image:
/// the same volume, and every face, edge and vertex has the same area, centroid and place.
fn plate_with_wave(height: f64) -> BrepDesc {
    let mut d = models::box_desc([0.0; 3], [60.0, 40.0, 5.0]);
    let pole = |k: usize| {
        let (i, j) = (k / 3, k % 3);
        let z = match (i, j) {
            (1, 1) => height,
            (3, 1) => -height,
            _ => 0.0,
        };
        [15.0 * i as f64, 20.0 * j as f64, 5.0 + z]
    };
    d.faces[1].surface = BrepSurface::BSpline(BSplineSurface {
        u_degree: 4,
        v_degree: 2,
        nu: 5,
        nv: 3,
        poles: (0..15).map(pole).collect(),
        weights: None,
        u_knots: vec![0.0, 1.0],
        u_mults: vec![5, 5],
        v_knots: vec![0.0, 1.0],
        v_mults: vec![3, 3],
        u_periodic: false,
        v_periodic: false,
    });
    d.validate().expect("the wave");
    d
}

/// [`part_of`] the plate with its hole at `hole`.
fn part(hole: (f64, f64), lift: &str, nose: &str) -> ParamModel {
    part_of(plate_with_hole(hole.0, hole.1), lift, nose)
}

/// A part: a parametric socket, the frozen `plate` moved up by `lift`, and a nose of length `nose`
/// made after it. Its parameter `hx` drives nothing: where datum builds the hole, the frozen
/// plate does not follow.
fn part_of(plate: BrepDesc, lift: &str, nose: &str) -> ParamModel {
    let mut b = ModelBuilder::new("teil");
    b.param("h", mm(8.0)).unwrap();
    b.param("hx", mm(20.0)).unwrap();
    let c = b.component("teil", ComponentRole::Made);
    let (sockel, platte, nase) = (b.body(c, "sockel"), b.body(c, "platte"), b.body(c, "nase"));
    let block = |b: &mut ModelBuilder, name: &str, size: [&str; 2], length: &str, body| {
        let curve = Curve::Rect {
            corner: b.p2("0mm", "0mm").unwrap(),
            width: b.e(size[0]).unwrap(),
            height: b.e(size[1]).unwrap(),
        };
        let profile = b.sketch(c, name, SketchPlane::Base(BasePlane::XY), vec![curve]);
        let distance = b.e(length).unwrap();
        b.feature(
            c,
            &format!("{name} extrude"),
            FeatureKind::Extrude {
                profile,
                distance,
                direction: ExtentDirection::Positive,
                op: BodyOp::New(body),
            },
        );
    };
    block(&mut b, "sockel", ["60mm", "40mm"], "h", sockel);
    b.feature(
        c,
        "platte",
        FeatureKind::Frozen(Frozen {
            body: platte,
            geometry: FrozenRef {
                id: "platte".to_string(),
                brep: Some(Box::new(plate)),
            },
            ignores: Vec::new(),
            reason: String::new(),
        }),
    );
    let offset = b.v3("0mm", "0mm", lift).unwrap();
    b.feature(
        c,
        "platte move",
        FeatureKind::Move {
            bodies: vec![platte],
            motion: Motion::Translate { offset },
        },
    );
    block(&mut b, "nase", ["10mm", "10mm"], nose, nase);
    let id = b.identity().unwrap();
    b.occurrence(None, "teil", c, id);
    b.finish().unwrap()
}

/// The part's scripts of a documents export.
fn calls(m: &ParamModel) -> DocumentCalls {
    let options = EmitOptions {
        stem: "teil.fusion".to_string(),
        scope: Scope::Component(ComponentId(0)),
        report: true,
        parameters: None,
    };
    DocumentWriter::new(m)
        .part_calls(&options, 1 << 20, None, false)
        .expect("the part's scripts")
}

/// The stamps of the frozen bodies of `c`.
fn frozen(c: &DocumentCalls) -> &[String] {
    c.stamps.frozen.as_deref().unwrap_or_default()
}

const HOLE: (f64, f64) = (20.0, 20.0);

/// Numbers of a frozen body, a motion, and their stamps without and with it.
const DATA: [f64; 8] = [
    0.0,
    8.0,
    -0.0,
    1.5,
    -2.25,
    0.30000000000000004,
    1e-9,
    12345.678,
];
const AT: [f64; 12] = [1.0, 0.0, 0.0, 5.0, 0.0, 1.0, 0.0, -7.5, 0.0, 0.0, 1.0, 8.0];
const STAMPS: [&str; 2] = ["f1:8a6538839407a817", "f1:d911c74a84ed4d08"];

// Value: protects=a changed frozen body is visible everywhere a saved document is judged: the
// stamp of its exact geometry (its data and the pose it is built at), the build's structure, and
// the group mark after it, so a resumed rebuild never keeps it; an unchanged one keeps its stamp
// and its marks while another feature changes; fails_when=the stamp or the mark leaves out the
// data or the pose, or depends on another feature; why_new=a hole moved inside a frozen plate kept
// volume, area, box and every mark, and was stamped current; seam=DocumentWriter::part_calls;
// no_claim=Fusion
#[test]
fn a_hole_moved_inside_a_frozen_plate_changes_its_stamp_and_the_marks_after_it() {
    let base = calls(&part(HOLE, "8mm", "12mm"));
    let marks = |c: &DocumentCalls| mark_hashes(&c.resume);
    let structure = |c: &DocumentCalls| sync::structure(&[&c.resume], &[&c.identity]);
    assert_eq!(frozen(&base).len(), 1, "{:?}", base.stamps);
    // The mark of the group that builds the plate (a mark's hash is the build BEFORE it): the last
    // one a rebuild may resume at when the plate changed.
    let build = base.resume.find("= [datumFrozen_platte(root, [");
    let build = build.expect("built at its pose");
    let own = mark_hashes(&base.resume[..build]).len() - 1;
    assert!(own + 1 < marks(&base).len(), "{}", base.resume);
    for (what, changed) in [
        ("hole", part((40.0, 20.0), "8mm", "12mm")),
        ("pose", part(HOLE, "9mm", "12mm")),
    ] {
        let c = calls(&changed);
        assert_ne!(c.stamps, base.stamps, "{what}");
        assert_ne!(structure(&c), structure(&base), "{what}");
        let (a, b) = (marks(&base), marks(&c));
        assert_eq!(a.len(), b.len(), "{what}");
        let kept = a.iter().zip(&b).take_while(|(x, y)| x == y).count();
        assert_eq!(kept, own + 1, "{what}: no mark after the plate is kept");
    }
    let other = calls(&part(HOLE, "8mm", "14mm"));
    assert_ne!(structure(&other), structure(&base), "the nose changed");
    assert_eq!(other.stamps, base.stamps);
    assert_eq!(marks(&other)[..=own + 1], marks(&base)[..=own + 1]);
}

// Value: protects=the stamp datum compares a saved document with (Rust) is the one the build
// script stamps (its datumFrozenStamp): the values here are what node printed for that function;
// fails_when=either side changes alone, which would rebuild every part with a frozen body on each
// update; why_new=the two are written in two languages; seam=brep::frozen_stamp; no_claim=the
// script's side is run by the ignored test below
#[test]
fn the_stamp_of_a_frozen_body_is_the_one_its_script_computes() {
    assert_eq!(brep::frozen_stamp(&DATA, None), STAMPS[0]);
    assert_eq!(brep::frozen_stamp(&DATA, Some(&AT)), STAMPS[1]);
    // two signs changed at once (a mirrored hole) are another stamp
    let mut flipped = DATA;
    flipped[1] = -DATA[1];
    flipped[3] = -DATA[3];
    assert_ne!(
        brep::frozen_stamp(&flipped, None),
        brep::frozen_stamp(&DATA, None)
    );
}

// Value: protects=the edit refuses another frozen body BEFORE it sets anything, and only by its
// exact geometry (the stamp; without one, a document of an older export, the numbers that define
// every face and edge), and the update of the parameters checks the export's own stamps before it
// recomputes; fails_when=the comparison goes back to volume and area (of the body or of its faces),
// moves behind the first value set, or an unstamped body is accepted without being compared;
// why_new=the moved hole, a free-form face mirrored in place; seam=the scripts'
// text (their behaviour: the ignored test below); no_claim=Fusion
#[test]
fn the_edit_and_the_update_compare_the_exact_geometry_of_a_frozen_body() {
    let m = part(HOLE, "8mm", "12mm");
    let c = calls(&m);
    assert!(
        c.resume
            .contains("bf.attributes.add('datum', 'frozen', datumFrozenStamp(d, m));"),
        "{}",
        c.resume
    );
    let edit = sync::part_edit_script(&m, ComponentId(0), "teil", &c.identity).expect("an edit");
    let at = |s: &str| edit.find(s).unwrap_or_else(|| panic!("no `{s}`: {edit}"));
    let set = at("t.expression = u.expression;");
    assert!(at("if (old.value !== now.value) bad('frozen body ' + y.name + ' changed');") < set);
    assert!(at("if (!datumSameShape(p!, q!)) bad(") < set);
    assert!(at("if (!p || !q) bad(") < at("x.attributes.add('datum', 'frozen', now.value);"));
    for of in ["q.geometry", "e.geometry"] {
        at(&format!("g = {of}, [len, num] = datumDefinition(g);"));
    }
    at("[ok, ...data] = g.getData()");
    let marks = mark_hashes(&c.resume);
    let update =
        sync::part_update_script(&m, ComponentId(0), "teil", &c.identity, &marks, &c.stamps);
    let check = format!("checkFrozen('teil', ['{}']);", frozen(&c)[0]);
    let run = &update[update.find("function run()").expect("run")..];
    assert!(
        run.find(&check).expect("the check") < run.find("DESIGN.computeAll();").expect("computed"),
        "{run}"
    );
    assert!(update.contains("function checkFrozen("), "{update}");
    // A part without a frozen body has nothing to check.
    let none = sync::part_update_script(
        &m,
        ComponentId(0),
        "teil",
        &c.identity,
        &marks,
        &Stamps::default(),
    );
    assert!(!none.contains("checkFrozen"), "{none}");
}

// Value: protects=an edit in place never keeps a feature on the entity it took before: once
// everything is set, every face of the finished part is compared with the new build's (a fillet
// moved to an equal corner keeps volume, area and box, and was stamped current in Fusion);
// fails_when=the comparison is dropped or runs before the last recompute; why_new=reproduced in a
// desktop Fusion on 2026-12-23; seam=the script's text (its behaviour: the ignored test below);
// no_claim=Fusion's own centroids
#[test]
fn the_edit_compares_every_face_of_the_finished_part() {
    let m = part(HOLE, "8mm", "12mm");
    let edit = sync::part_edit_script(&m, ComponentId(0), "teil", "x").expect("an edit");
    let check = "if (!datumSameShape(datumFaces(T), datumFaces(S), 1e-5, 1e-5)) bad(";
    let at = edit.find(check).unwrap_or_else(|| panic!("{edit}"));
    assert!(edit.rfind("T.computeAll();").expect("recomputed") < at);
    assert!(at < edit.find("return { dimensions:").expect("the reply"));
}

/// The parameter check of `param` on `m`, where datum builds `there`: what its steps do and their
/// scripts. Both are measured alike, as a hole moved inside a plate is.
fn param_check(m: &ParamModel, there: &ParamModel, param: &str) -> Vec<(String, String)> {
    let measured = |m: &ParamModel| {
        let mut m = m.clone();
        m.components[0].expect = Some(PartExpect {
            solids: 1,
            volume: 31_058.6,
            area: 9_000.0,
            min: [0.0; 3],
            max: [60.0, 40.0, 13.0],
            turning: 0.0,
            threads: 0,
        });
        m
    };
    let (m, there) = (measured(m), measured(there));
    let parts = documents::part_documents(&m);
    documents::parameter_check_scripts(&m, &there, &parts, param, mm(40.0)).expect("the steps")
}

// Value: protects=the parameter check compares a frozen body datum builds differently at the
// checked value by its stamp there, also in a part that does not read the parameter and measures
// the same; fails_when=the part is left out of the steps or only measured, and is reported
// followed; why_new=a hole at a parameter inside a frozen plate moves in datum, not in Fusion;
// seam=documents::parameter_check_scripts; no_claim=Fusion
#[test]
fn a_parameter_check_compares_a_frozen_body_that_does_not_follow() {
    let base = part(HOLE, "8mm", "12mm");
    let moved = part((40.0, 20.0), "8mm", "12mm");
    let stamp = frozen(&calls(&moved))[0].clone();
    let steps = param_check(&base, &moved, "hx");
    let of = |label: &str| {
        let step = steps.iter().find(|(l, _)| l == label);
        &step.unwrap_or_else(|| panic!("no step `{label}`")).1
    };
    let there = of("part teil");
    let check = format!("); checkFrozen('teil', ['{stamp}']); }} catch (err) {{ followed = false;");
    assert!(there.contains(&check), "{there}");
    assert!(there.contains("function checkFrozen("), "{there}");
    assert!(!of("part teil back").contains("checkFrozen"));
    // The same plate, also when its numbers round differently there: nothing to compare.
    for same in [HOLE, (20.0 + 1e-10, 20.0)] {
        let there = part(same, "8mm", "12mm");
        let steps = param_check(&base, &there, "hx");
        assert!(steps.iter().all(|(l, _)| !l.starts_with("part ")));
        // (the socket reads h)
        let steps = param_check(&base, &there, "h");
        assert!(steps.iter().any(|(l, _)| l == "part teil"));
        assert!(steps.iter().all(|(_, s)| !s.contains("checkFrozen")));
    }
}

// Value: protects=the scripts' own functions, run: the hole moved inside a frozen plate, or its
// free-form face mirrored in place, is refused by the edit with nothing set, also in a document
// without stamps; the unchanged plate is still edited when another feature changed (and stamped,
// where the document had no stamp); the update refuses an unstamped or another plate; the
// parameter check reports the plate that stayed; fails_when=the edit accepts by the volume, area
// or centroid of the body or its faces; why_new=script text alone does not show the decision;
// seam=datumFrozenBody, datumEdit and checkFrozen as the export writes them, on a fake of the
// objects they use; no_claim=Fusion's own objects (attributes and sourceBodies of a BaseFeature,
// getData of a NURBS surface or curve are the documented API, not run)
#[test]
#[ignore = "needs node (22.13 or later) on PATH"]
fn node_runs_the_edit_and_the_update_against_a_fake_fusion() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("fusion_frozen_edit");
    std::fs::create_dir_all(&dir).expect("a directory");
    let write = |name: &str, text: &str| std::fs::write(dir.join(name), text).expect(name);
    for (name, m) in [
        ("base", part(HOLE, "8mm", "12mm")),
        ("hole", part((40.0, 20.0), "8mm", "12mm")),
        ("nudge", part((20.0002, 20.0), "8mm", "12mm")),
        ("pose", part(HOLE, "9mm", "12mm")),
        ("wave", part_of(plate_with_wave(4.0), "8mm", "12mm")),
        ("flip", part_of(plate_with_wave(-4.0), "8mm", "12mm")),
    ] {
        let c = calls(&m);
        write(&format!("{name}.ts"), &c.resume);
        write(&format!("{name}.stamp"), &frozen(&c)[0]);
        if name == "base" {
            let id = ComponentId(0);
            let edit = sync::part_edit_script(&m, id, "teil", &c.identity).expect("an edit");
            write("edit.ts", &edit);
            let marks = mark_hashes(&c.resume);
            let update = sync::part_update_script(&m, id, "teil", &c.identity, &marks, &c.stamps);
            write("update.ts", &update);
            let stamps = Stamps {
                letters: Some(vec!["d1".to_string()]),
                ..Stamps::default()
            };
            let update = sync::part_update_script(&m, id, "teil", &c.identity, &marks, &stamps);
            write("letters.ts", &update);
        }
    }
    let steps = param_check(
        &part(HOLE, "8mm", "12mm"),
        &part((40.0, 20.0), "8mm", "12mm"),
        "hx",
    );
    for label in ["part teil", "part teil back"] {
        let (_, script) = steps.iter().find(|(l, _)| l == label).expect(label);
        write(&format!("{}.ts", label.replace(' ', "-")), script);
    }
    write(
        "stamps.js",
        &format!("[datumFrozenStamp({DATA:?}), datumFrozenStamp({DATA:?}, {AT:?})].join(' ')"),
    );
    write("stamps.txt", &STAMPS.join(" "));
    let harness = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/js/frozen_edit.mjs");
    let out = std::process::Command::new("node")
        .args([harness.as_ref(), dir.as_os_str()])
        .output()
        .expect("node runs");
    let text = String::from_utf8_lossy(&out.stdout);
    let errors = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{text}\n{errors}");
    println!("{text}");
}
