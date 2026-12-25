//! The parametric export of ASSEMBLIES (`datum_param::export`, `docs/targets/MODEL.md` §3,
//! `docs/targets/JOINTS.md`) checked on the OCCT backend with the replay
//! (`datum_param::replay`): every assembly is lowered to its component tree and its JOINTS,
//! then the model is replayed and compared with datum's own build — each made component
//! against its part's root in its own frame (what `datum export` writes), each member
//! occurrence against datum's PLACED member and each fastener / panel nut against the item of
//! datum's assembled STEP (what `datum assembly -o` writes) — at the default point AND at a
//! point moving each parameter. The poses come from the joints: at a moved point only an
//! occurrence the export warned about (`W0920`) or a component frozen at export (`W0910`) may
//! deviate.

#[macro_use]
#[path = "../../datum-cli/tests/in_parts/mod.rs"]
mod in_parts;

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use datum_core::pipeline::CompileInput;
use datum_core::units::{Dimension, Quantity};
use datum_occt::OcctBackend;
use datum_param::export::{lower, prepare, LowerOptions, Lowered};
use datum_param::lower::assembly::{Placed, Source};
use datum_param::model::{FeatureKind, GuardStatus, ParamModel, ParamRole};
use datum_param::replay::{check_against_datum, deviations, DatumMapping, DatumSource, Deviation};

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

/// The replay mapping of a lowered deliverable: every made / reference component to its
/// first copy's shape, every member occurrence to its member shape, every hardware item
/// to its item of datum's assembled STEP (by name).
fn mapping(l: &Lowered) -> DatumMapping {
    let mut m = DatumMapping::default();
    for (pc, id) in l.plan.components.iter().zip(&l.deliverable.components) {
        if let Source::Made(s) | Source::Reference(s) = pc.source {
            m.components.push((*id, s));
        }
    }
    for (occ, path) in l.plan.occurrences.iter().zip(&l.deliverable.paths) {
        match occ.placed {
            Placed::Member(i) => m.occurrences.push((path.clone(), l.plan.members[i])),
            Placed::Fastener(_) | Placed::Nut(_) | Placed::Spring(_) => {
                m.hardware.push((path.clone(), occ.path.join("/")))
            }
        }
    }
    m
}

fn lowered(path: &Path) -> Result<Lowered, String> {
    let prepared = prepare(CompileInput::Path(path), None, &BTreeMap::new())
        .map_err(|d| format!("prepare: {:?}", d.first().map(|d| &d.message)))?;
    let mut b = backend();
    lower(&prepared, &mut b, &LowerOptions::default())
        .map_err(|d| format!("lower: {:?}", d.first().map(|d| &d.message)))
}

/// Every `.datum` file and module directory under `dir`, sorted.
fn inputs_under(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let Ok(rd) = std::fs::read_dir(dir) else {
        return out;
    };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() || p.extension().is_some_and(|x| x == "datum") {
            out.push(p);
        }
    }
    out.sort();
    out
}

/// The moved point of each free, non-structural Length / Angle parameter: `× 1.25` (a
/// guard the model holds must keep holding there, else the parameter is skipped).
fn moved_points(m: &ParamModel) -> Vec<(String, BTreeMap<String, Quantity>)> {
    let mut out = Vec::new();
    for p in &m.params {
        if p.structural || !matches!(p.role, ParamRole::Free { .. }) {
            continue;
        }
        if p.dim != Dimension::Length && p.dim != Dimension::Angle {
            continue;
        }
        let mut point = m.default_point();
        let v = p.default.value;
        let moved = if v == 0.0 { 1.0 } else { v * 1.25 };
        point.insert(p.name.clone(), Quantity::new(moved, p.dim));
        let ev = m.evaluate(&point);
        if ev.issues.is_empty() && ev.guards.iter().all(|g| *g == GuardStatus::Holds) {
            out.push((p.name.clone(), point));
        }
    }
    out
}

/// The sites that may deviate when `param` moves: an occurrence whose pose is warned fixed
/// (`W0920` → a fixed number `occurrence <name>`), a component frozen ignoring `param` and
/// every occurrence of it.
fn allowed(m: &ParamModel, param: &str) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    for f in &m.fixed {
        if let Some(name) = f.site.strip_prefix("occurrence ") {
            if f.depends_on.iter().any(|d| d == param) {
                out.insert(format!("occurrence {name}"));
            }
        }
    }
    let frozen: Vec<usize> = m
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| {
            c.features.iter().any(|f| {
                matches!(&f.kind, FeatureKind::Frozen(z) if z.ignores.iter().any(|p| p == param))
            })
        })
        .map(|(i, _)| i)
        .collect();
    for &c in &frozen {
        out.insert(format!("component {}", m.components[c].name));
    }
    for (_, name, occ) in datum_param::model::walk_occurrences(m, 100_000) {
        if frozen.contains(&occ.component.0) {
            out.insert(format!("occurrence {name}"));
        }
    }
    out
}

fn site(d: &Deviation) -> &str {
    match d {
        Deviation::Differs { site, .. } | Deviation::Failed { site, .. } => site,
    }
}

/// One assembly's replay: the default point must reproduce datum exactly; at every moved
/// point only the allowed sites may deviate. Returns the report lines (case, point, the
/// largest relative deviation, the deviating sites) and the failures.
fn check(case: &str, l: &Lowered, path: &Path) -> (Vec<String>, Vec<String>) {
    let map = mapping(l);
    let m = &l.model;
    let mut points = vec![("default".to_string(), m.default_point())];
    points.extend(moved_points(m));
    let mut b = backend();
    let cmp = check_against_datum(
        m,
        DatumSource {
            input: CompileInput::Path(path),
            function: None,
        },
        &map,
        &points.iter().map(|(_, p)| p.clone()).collect::<Vec<_>>(),
        &mut b,
    );
    let mut lines = Vec::new();
    let mut failures = Vec::new();
    for (pi, (name, point)) in points.iter().enumerate() {
        let here: Vec<_> = cmp.iter().filter(|c| c.point == pi).cloned().collect();
        let worst = here
            .iter()
            .filter_map(|c| c.outcome.as_ref().ok())
            .map(|(d, r)| d.max_difference(r))
            .fold(0.0f64, f64::max);
        let dev = deviations(&here);
        let ok: BTreeSet<String> = if pi == 0 {
            BTreeSet::new()
        } else {
            allowed(m, name)
        };
        let mut sites: Vec<String> = dev.iter().map(|d| site(d).to_string()).collect();
        sites.dedup();
        let value = point
            .get(name)
            .map(datum_core::ir::format_quantity)
            .unwrap_or_default();
        lines.push(format!(
            "{case} | {} | {} compared | max rel {worst:.1e} | {}",
            if pi == 0 {
                "default".to_string()
            } else {
                format!("{name} = {value}")
            },
            here.len(),
            if sites.is_empty() {
                "—".to_string()
            } else {
                format!("deviates: {}", sites.join(", "))
            }
        ));
        for d in dev {
            if !ok.contains(site(&d)) {
                failures.push(format!("{case} at {name}: {d}"));
            }
        }
    }
    (lines, failures)
}

/// Every example whose deliverable is an assembly that lowers, plus the acceptance sources.
fn cases() -> Vec<PathBuf> {
    let mut out = inputs_under(&repo().join("examples"));
    out.push(repo().join("crates/datum-param/tests/acceptance/pegboard.datum"));
    out.push(repo().join("crates/datum-param/tests/acceptance/hinge.datum"));
    out
}

// Value: protects=every component, member occurrence and fastener / panel nut of every
// lowered assembly (nested, copies, purchased hardware, panel nuts, located glue / nest /
// bolt frames, a pivot, gears) reproduces datum at the default point, and at a point moving
// each parameter the joints put every part where datum's re-solve does (only W0920 / frozen
// sites may differ); bolted_assembly and the hinge follow every parameter; fails_when=a
// joint frame, its direction or its motion drifts from datum's solve, a warned pose is not
// the only deviation, a fastener stays behind; why_new=Phase 6 joints (poses follow the
// parameters); seam=the replay (OCCT); no_claim=real Fusion (the acceptance runs)
check_in_parts!(
    lowered_assemblies_follow_the_parameters_like_datum,
    follow_the_parameters
);

/// Cases that certainly are assemblies the export lowers.
const LOWERED: [&str; 6] = [
    "examples/sub_assembly.datum",
    "examples/bolted_assembly",
    "examples/panel_mount_nut.datum",
    "examples/glued_assembly.datum",
    "crates/datum-param/tests/acceptance/pegboard.datum",
    "crates/datum-param/tests/acceptance/hinge.datum",
];

fn follow_the_parameters(part: usize, parts: usize) {
    let cases = cases();
    for must in LOWERED {
        assert!(cases.contains(&repo().join(must)), "{must} is no case");
    }
    in_parts::check_part("lowered assembly", &cases, part, parts, |_, path| {
        let case = path.strip_prefix(repo()).unwrap_or(path);
        let case = case.display().to_string();
        match follows(&case, path) {
            Ok(failures) => failures,
            Err(why) if LOWERED.contains(&case.as_str()) => vec![format!("not checked: {why}")],
            Err(why) => {
                eprintln!("{case} is not checked: {why}");
                Vec::new()
            }
        }
    });
}

/// Lowers the assembly `path` and replays it ([`check`]): the failures, or why there is nothing
/// to check.
fn follows(case: &str, path: &Path) -> Result<Vec<String>, String> {
    let l = lowered(path)?;
    if l.plan.single {
        return Err("a single part".into());
    }
    let (mut lines, failures) = check(case, &l, path);
    // datum's own build of a deliberately broken example (`bad_fit`: an empty solid)
    // cannot be measured: nothing to compare the export with.
    if failures
        .iter()
        .any(|f| f.contains("measuring datum's shape"))
    {
        return Err("datum's own shape cannot be measured".into());
    }
    let warned: Vec<&str> = l
        .model
        .fixed
        .iter()
        .filter_map(|f| f.site.strip_prefix("occurrence "))
        .collect();
    if !warned.is_empty() {
        lines.push(format!("{case} | W0920: {}", warned.join(", ")));
    }
    eprintln!("{}", lines.join("\n"));
    Ok(failures)
}

// Value: protects=the Phase 6 promise on the cases the user named: bolted_assembly's plate b
// and both screws follow `plate_height` (6 → 8: b at z 8, the screws at −24) and `plate_d`
// with NO W0920, every body equal to datum's assembled STEP; the hinge's lever and cap follow
// `pin_x` / `plate_t`, its pivot a revolute joint limited to datum's range (reversed: the
// lever is the pivot's first operand); fails_when=a pose is fixed again or warned;
// why_new=Phase 6; seam=the replay (OCCT); no_claim=real Fusion (MODEL.md §3.2)
#[test]
fn bolted_plates_and_the_hinge_follow_every_parameter() {
    let path = repo().join("examples/bolted_assembly");
    let l = lowered(&path).expect("lowered");
    assert!(
        !l.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("W0920")),
        "{:?}",
        l.diagnostics
    );
    let mut point = l.model.default_point();
    point.insert("plate_height".into(), Quantity::mm(8.0));
    point.insert("plate_d".into(), Quantity::mm(50.0));
    let ev = l.model.evaluate(&point);
    let z: Vec<(String, f64)> = ev
        .poses
        .iter()
        .map(|p| (p.name.clone(), p.pose.trans[2]))
        .collect();
    assert_eq!(
        z,
        [
            ("a".to_string(), 0.0),
            ("b".to_string(), 8.0),
            ("ISO 4762 M8x40".to_string(), -24.0),
            ("ISO 4762 M8x40-2".to_string(), -24.0)
        ]
    );
    let mut b = backend();
    let dev = deviations(&check_against_datum(
        &l.model,
        DatumSource {
            input: CompileInput::Path(&path),
            function: None,
        },
        &mapping(&l),
        &[point],
        &mut b,
    ));
    assert!(dev.is_empty(), "{dev:#?}");

    let path = repo().join("crates/datum-param/tests/acceptance/hinge.datum");
    let l = lowered(&path).expect("lowered");
    assert!(
        !l.diagnostics.iter().any(|d| matches!(
            d.code.as_deref(),
            Some("W0920" | "W0901" | "W0940" | "W0941")
        )),
        "{:?}",
        l.diagnostics
    );
    let j = &l.model.joints[0];
    assert_eq!(
        j.kind,
        datum_param::model::JointKind::Revolute {
            axis: datum_param::model::Axis::Z
        }
    );
    let lim = j.limits.expect("limits");
    let deg = |id| {
        l.model
            .default_value(id)
            .map(|q| (q.value.to_degrees() * 1e9).round() / 1e9)
            .unwrap_or(f64::NAN)
    };
    assert_eq!((deg(lim.lo), deg(lim.hi)), (-60.0, 30.0));
    let mut point = l.model.default_point();
    point.insert("pin_x".into(), Quantity::mm(12.0));
    point.insert("plate_t".into(), Quantity::mm(12.0));
    let mut b = backend();
    let dev = deviations(&check_against_datum(
        &l.model,
        DatumSource {
            input: CompileInput::Path(&path),
            function: None,
        },
        &mapping(&l),
        &[point],
        &mut b,
    ));
    assert!(dev.is_empty(), "{dev:#?}");
}

// Value: protects=a retained hinge (`joint(barrel, pin)`, turning about its frames' +X) is a
// REVOLUTE joint about x whose twist at the pose sits in the base frame (a target's joint
// angle turns about z), its range moved with it, and the replay puts the arm where datum does;
// fails_when=the hinge is exported rigid, about z, or its pose drifts; why_new=Phase 6, the
// joint kinds of the retained joints; seam=the replay (OCCT); no_claim=real Fusion
#[test]
fn a_retained_hinge_is_a_revolute_joint_about_x() {
    let src = r#"
        fn main() { process fdm; emit rig(); }
        fn rig() -> Part {
            let k = hinge_joint(8mm, 12mm, -30deg, 30deg, keyed);
            let barrel = move(k.barrel, 0mm, 0mm, k.receiver_bottom);
            let base = fuse(move(box(14mm, 30mm, 4mm), -7mm, -15mm, -4mm), barrel);
            let pin = move(k.pin, 0mm, 0mm, k.receiver_bottom);
            let arm = fuse(move(box(30mm, 14mm, 3mm), -15mm, -7mm, k.receiver_bottom + k.mover_top), pin);
            joint(barrel, pin);
            return assembly(base, arm);
        }
    "#;
    let prepared = prepare(CompileInput::Source(src), None, &BTreeMap::new()).expect("prepared");
    let mut b = backend();
    let l = lower(&prepared, &mut b, &LowerOptions::default()).expect("lowered");
    let m = &l.model;
    assert_eq!(m.joints.len(), 1, "{:#?}", m.joints);
    assert_eq!(
        m.joints[0].kind,
        datum_param::model::JointKind::Revolute {
            axis: datum_param::model::Axis::X
        }
    );
    let angle = m.default_value(m.joints[0].angle).expect("angle").value;
    assert_eq!(angle, 0.0, "the twist is in the base frame");
    let mut b = backend();
    let dev = deviations(&check_against_datum(
        m,
        DatumSource {
            input: CompileInput::Source(src),
            function: None,
        },
        &mapping(&l),
        &[m.default_point()],
        &mut b,
    ));
    assert!(dev.is_empty(), "{dev:#?}");
}

// Value: protects=a full-turn pivot placed at its UPPER stop (`at = 360°`, range 0° … 360°) is
// exported at the turn datum placed it at (the pose's principal angle reads 0°), so the
// Fusion joint's limits run −360° … 0° from the pose — never 0° … 360°, the wrong way — and
// the replay still puts the lever where datum does; fails_when=the lowering reads the turn
// off the pose (atan2) again; why_new=review finding eval.rs:374; seam=the lowering's joint
// turn + the replay (OCCT); no_claim=real Fusion
#[test]
fn a_full_turn_pivot_at_its_upper_stop_is_exported_at_that_turn() {
    let src =
        std::fs::read_to_string(repo().join("crates/datum-param/tests/acceptance/hinge.datum"))
            .expect("the hinge")
            .replace("-30.0deg, 60.0deg);", "0.0deg, 360.0deg, 360.0deg);");
    assert!(src.contains("0.0deg, 360.0deg, 360.0deg);"), "{src}");
    let prepared = prepare(CompileInput::Source(&src), None, &BTreeMap::new()).expect("prepared");
    let mut b = backend();
    let l = lower(&prepared, &mut b, &LowerOptions::default()).expect("lowered");
    let m = &l.model;
    let lever = m
        .joints
        .iter()
        .find(|j| matches!(j.kind, datum_param::model::JointKind::Revolute { .. }))
        .unwrap_or_else(|| panic!("a revolute joint: {:#?}", m.joints));
    let value = |id| m.default_value(id).expect("a value").value;
    let limits = lever.limits.expect("limited");
    let (angle, lo, hi) = (value(lever.angle), value(limits.lo), value(limits.hi));
    let tau = std::f64::consts::TAU;
    assert!(
        (angle.abs() - tau).abs() < 1e-9,
        "the turn datum placed it at, not the principal 0: {angle} in {lo} … {hi}"
    );
    // The Fusion limits, relative to the pose: the whole range lies on one side.
    let ts = datum_param::target::ParamTarget::emit(
        &datum_param::targets::fusion::FusionTarget,
        m,
        &datum_param::target::EmitOptions::default(),
    )
    .expect("emitted")
    .remove(0)
    .contents;
    let line = ts
        .lines()
        .find(|l| l.contains("rotationLimits"))
        .unwrap_or_else(|| panic!("{ts}"));
    let num = |key: &str| -> f64 {
        let at = line.find(key).unwrap() + key.len();
        line[at..]
            .split(';')
            .next()
            .unwrap()
            .trim()
            .parse()
            .unwrap()
    };
    let (min, max) = (num("minimumValue = "), num("maximumValue = "));
    assert!(
        (max - min - tau).abs() < 1e-9 && (min.abs() < 1e-9 || max.abs() < 1e-9) && min < max,
        "{line}"
    );
    assert!(
        (lo - angle - min).abs() < 1e-9 && (hi - angle - max).abs() < 1e-9,
        "{line}"
    );
    let mut b = backend();
    let dev = deviations(&check_against_datum(
        m,
        DatumSource {
            input: CompileInput::Source(&src),
            function: None,
        },
        &mapping(&l),
        &[m.default_point()],
        &mut b,
    ));
    assert!(dev.is_empty(), "{dev:#?}");
}

// Value: protects=a bolt without a locator has its head in its counterbore in the parametric export as in
// the assembled STEP, also where nothing else of the assembly has to be measured, and stays there when a
// parameter moves, or the export says so; fails_when=the solids are not asked and the head is put on top
// of the stack; why_new=only a located bolt was measured; seam=the replay (OCCT); no_claim=real Fusion
#[test]
fn a_bolt_without_a_locator_sits_in_its_counterbore() {
    let design = |lid: &str, screws: &str| {
        format!(
            "struct Hole {{ d: Length }}
fn bar(d: Length, from: Length, to: Length) -> Solid {{
    return move(cylinder(d, to - from, datum_z()), 0mm, 0mm, from);
}}
fn plate(w: Length, from: Length, to: Length) -> Solid {{
    return move(box(w, w, to - from), -w / 2, -w / 2, from);
}}
fn main() {{ process fdm; emit bolted(); }}
pub fn bolted(thick: Length = 9mm, seat: Length = 5mm) -> Part {{
    let base = cut(plate(60mm, -20mm, 0mm), fuse(bar(2.5mm, -15mm, 1mm), move(bar(3mm, -15mm, 1mm), 25mm, 0mm, 0mm)));
    let lid = {lid};
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), {screws});
    return assembly(base, lid);
}}
"
        )
    };
    let sunk = "cut(plate(20mm, 0mm, thick), fuse(bar(3.4mm, -1mm, thick + 1mm), bar(8mm, seat, thick + 1mm)))";
    let flat = "bore_hole(cylinder(20mm, thick, datum_z()), 3.4mm, datum_z())";
    let dir = std::env::temp_dir().join(format!("datum_sunk_bolt_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for (name, lid, screws, tip) in [
        ("sunk", sunk, "cap_screw(M3, 8)", -3.0),
        ("washer", sunk, "cap_screw(M3, 8), plain_washer(M3)", -2.5),
        ("flat", flat, "cap_screw(M3, 12)", -3.0),
    ] {
        let path = dir.join(format!("{name}.datum"));
        std::fs::write(&path, design(lid, screws)).unwrap();
        let l = lowered(&path).expect("lowered");
        let placed = l.plan.occurrences.iter().zip(&l.deliverable.paths);
        let screw = placed
            .clone()
            .find(|(o, _)| o.path[0].starts_with("ISO 4762"));
        let at = screw.expect("a screw").0.pose.trans;
        assert!(
            at[0].hypot(at[1]).hypot(at[2] - tip) < 1e-6,
            "{name}: its tip at {at:?}, not {tip} mm"
        );
        let failures = follows(name, &path).expect("checked");
        assert!(failures.is_empty(), "{failures:#?}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
