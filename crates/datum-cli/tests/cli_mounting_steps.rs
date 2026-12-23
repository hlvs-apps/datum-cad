//! The mounting as the viewer shows it, against the search that found it: every body comes once
//! and ends in its place, nothing jumps, and nothing goes through anything on the way. What is
//! measured is what the viewer gets, on the shapes it draws. Requires the default `occt` feature.
#![cfg(feature = "occt")]

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use datum_core::geom::{BBox, GeometryBackend, Handle};
use datum_occt::OcctBackend;
use datum_view_proto::{
    decode_scene, pose_at, Answer, Mounting, Mountings, Pose, Query, Scene, Step, Track,
};

#[macro_use]
mod in_parts;
use in_parts::check_part;

// The files and lines the child processes exchange with their parent, as the server compiles them.
#[allow(dead_code)]
#[path = "../src/display/protocol.rs"]
mod protocol;
use protocol::{Ask, Reply, SavedBody, BODIES_FILE, SCENE_FILE};

/// A design as the viewer has it.
struct Shown {
    out: tempfile::TempDir,
    scene: Scene,
    mountings: Mountings,
    /// How many of its assemblies the search has found an order for.
    ordered: usize,
}

fn datum(command: &str) -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg(command).env("DATUM_GATE_CACHE", "off");
    c
}

fn said(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// `None`: a design with errors, or without an assembly.
fn shown(design: &Path) -> Option<Shown> {
    let out = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
    let built = datum("__display-build")
        .arg(design)
        .arg("--out")
        .arg(out.path())
        .output()
        .unwrap();
    if !built.status.success() {
        assert_eq!(built.status.code(), Some(1), "{}", said(&built.stderr));
        return None;
    }
    let scene = decode_scene(&std::fs::read(out.path().join(SCENE_FILE)).unwrap()).unwrap();
    if scene.assemblies.is_empty() {
        return None;
    }
    let mut child = datum("__display-mounting")
        .arg(out.path())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let ask = Ask {
        request: 1,
        query: Query::Mounting,
    };
    let ask = serde_json::to_string(&ask).unwrap();
    writeln!(child.stdin.take().unwrap(), "{ask}").unwrap();
    let done = child.wait_with_output().unwrap();
    let log = said(&done.stderr);
    // Reading it asks `Mountings::check`: every body comes once and ends in its place.
    let reply: Reply = serde_json::from_slice(&done.stdout)
        .unwrap_or_else(|e| panic!("{}: {e}\n{log}", design.display()));
    let mountings = match reply.result {
        Ok(Answer::Mounting(found)) => found,
        other => panic!("{}: {other:?}\n{log}", design.display()),
    };
    Some(Shown {
        out,
        scene,
        mountings,
        ordered: log.lines().filter(|l| l.starts_with("ORDERED")).count(),
    })
}

fn source(source: &str) -> (tempfile::TempDir, PathBuf) {
    let folder = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
    // Its own project file, so one further up is not looked for.
    std::fs::write(folder.path().join("datum.toml"), "").unwrap();
    let design = folder.path().join("design.datum");
    std::fs::write(&design, source).unwrap();
    (folder, design)
}

fn example(name: &str) -> PathBuf {
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    here.join("../../examples").join(name)
}

fn fixture(name: &str) -> PathBuf {
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    here.join("tests/fixtures").join(name)
}

impl Shown {
    fn name(&self, node: u32) -> &str {
        &self.scene.nodes[node as usize].name
    }

    /// The assemblies with an order.
    fn mounted(&self) -> impl Iterator<Item = &Mounting> {
        let all = self.mountings.assemblies.iter();
        all.filter(|m| m.no_order.is_none())
    }

    /// Where the corners of a body are.
    fn corners(&self, node: u32, pose: Pose) -> Vec<[f64; 3]> {
        let b = self.scene.nodes[node as usize]
            .bbox
            .expect("a body with a box");
        let corner = |i: usize| -> [f64; 3] {
            std::array::from_fn(|k| if i >> k & 1 == 1 { b.max[k] } else { b.min[k] })
        };
        (0..8).map(|i| pose.point(corner(i))).collect()
    }
}

fn far_apart(a: &[[f64; 3]], b: &[[f64; 3]]) -> f64 {
    let far =
        |(p, q): (&[f64; 3], &[f64; 3])| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f64>().sqrt();
    a.iter().zip(b).map(far).fold(0.0, f64::max)
}

// ---------------------------------------------------------------------------
// Every design
// ---------------------------------------------------------------------------

check_in_parts!(
    every_mounting_brings_every_body_home,
    brings_everything_home
);

fn brings_everything_home(part: usize, parts: usize) {
    let designs = in_parts::designs();
    assert!(
        designs.len() >= 100,
        "the list looks wrong: {}",
        designs.len()
    );
    check_part("mounting steps", &designs, part, parts, |_, path| {
        shown(path).map_or_else(Vec::new, |shown| flaws(&shown))
    });
}

/// What is wrong with the steps, whatever the design.
fn flaws(shown: &Shown) -> Vec<String> {
    let mut out = Vec::new();
    let mounted = shown.mounted().count();
    if mounted != shown.ordered {
        out.push(format!("{} orders, {mounted} shown", shown.ordered));
    }
    for (a, m) in shown
        .scene
        .assemblies
        .iter()
        .zip(&shown.mountings.assemblies)
    {
        if m.no_order.is_some() {
            continue;
        }
        let all = |ways: &[datum_view_proto::Way]| -> BTreeSet<u32> {
            ways.iter().map(|w| w.node).collect()
        };
        let names =
            |nodes: Vec<u32>| -> Vec<&str> { nodes.into_iter().map(|n| shown.name(n)).collect() };
        let (scene, own) = (all(&a.ways), all(&m.ways));
        if scene != own {
            let lost = names(scene.difference(&own).copied().collect());
            let more = names(own.difference(&scene).copied().collect());
            out.push(format!("never mounted: {lost:?}, and too much: {more:?}"));
        }
        for (i, step) in m.steps.iter().enumerate() {
            if step.text.is_empty() || step.text.contains('\0') {
                out.push(format!("step {}: {:?}", i + 1, step.text));
            }
            let begins = pose_at(&shown.scene, m, i, 0.0);
            let stands = |a: &datum_view_proto::Arrangement, n: u32| {
                shown.corners(n, a.pose(n).copied().unwrap_or(Pose::STILL))
            };
            let boxed = |n: &&u32| shown.scene.nodes[**n as usize].bbox.is_some();
            if let Some(before) = i.checked_sub(1) {
                let ended = pose_at(&shown.scene, m, before, 1.0);
                let there = m.steps[..i].iter().flat_map(|s| &s.brings);
                for n in there.filter(boxed) {
                    let by = far_apart(&stands(&ended, *n), &stands(&begins, *n));
                    if by > 1e-3 {
                        out.push(format!(
                            "step {}: `{}` jumps {by:.3} mm",
                            i + 1,
                            shown.name(*n)
                        ));
                    }
                }
                // Everything but the base comes from somewhere.
                let last = m.steps.len() - 1;
                let home = pose_at(&shown.scene, m, last, 1.0);
                for n in step.brings.iter().filter(boxed) {
                    if far_apart(&stands(&home, *n), &stands(&begins, *n)) < 1e-3 {
                        out.push(format!(
                            "step {}: `{}` is just there",
                            i + 1,
                            shown.name(*n)
                        ));
                    }
                }
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// What is shown is what was checked
// ---------------------------------------------------------------------------

/// What the search allows two bodies to have in common on the way (mm³), and at the end of it.
const ALLOWED: f64 = 1.0;

/// The bodies as the kernel has them.
struct Kernel {
    backend: OcctBackend,
    /// By the body they belong to.
    solids: BTreeMap<u32, Vec<Handle>>,
}

impl Kernel {
    fn of(shown: &Shown, mounting: &Mounting) -> Self {
        let mut backend = OcctBackend::new();
        let saved = std::fs::read(shown.out.path().join(BODIES_FILE)).unwrap();
        let saved: Vec<SavedBody> = serde_json::from_slice(&saved).unwrap();
        let bodies: BTreeSet<u32> = mounting.ways.iter().map(|w| w.node).collect();
        let of = shown.scene.nearest(|n| bodies.contains(&n).then_some(n));
        let mut solids: BTreeMap<u32, Vec<Handle>> = BTreeMap::new();
        for b in saved {
            if let Some(body) = of[b.node as usize] {
                let solid = backend.load_shape(&shown.out.path().join(b.file)).unwrap();
                solids.entry(body).or_default().push(solid);
            }
        }
        Kernel { backend, solids }
    }

    fn standing(&mut self, node: u32, pose: &Pose) -> Vec<(Handle, BBox)> {
        let [x, y, z, w] = pose.turn;
        let sine = (x * x + y * y + z * z).sqrt();
        let angle = 2.0 * sine.atan2(w);
        let axis = match sine > 1e-12 {
            true => [x / sine, y / sine, z / sine],
            false => [0.0, 0.0, 1.0],
        };
        let solids = self.solids.get(&node).cloned().unwrap_or_default();
        let there = solids.into_iter().map(|s| {
            let s = self.backend.locate(s, axis, angle, pose.shift).unwrap();
            (s, self.backend.measure_bbox(s).unwrap())
        });
        there.collect()
    }

    /// What two bodies have in common, mm³.
    fn common(&mut self, a: &[(Handle, BBox)], b: &[(Handle, BBox)]) -> f64 {
        let mut all = 0.0;
        for (a, a_box) in a {
            for (b, b_box) in b {
                let apart =
                    (0..3).any(|k| a_box.min[k] > b_box.max[k] || b_box.min[k] > a_box.max[k]);
                if !apart {
                    all += self.backend.common_volume(*a, *b).unwrap();
                }
            }
        }
        all
    }
}

/// Every place on the way where a moving body is in one that stands, or moves otherwise. `at`:
/// how many moments between two keys.
fn collisions(shown: &Shown, m: &Mounting, at: usize) -> Vec<String> {
    let mut kernel = Kernel::of(shown, m);
    let mut out = Vec::new();
    // Bodies that are in one another when all is mounted (a press fit, a bolt in the thread it is
    // modelled without, a spring's ends) are so on the last piece of the way too.
    let last = m.steps.len() - 1;
    let mut seated: BTreeMap<(u32, u32), f64> = BTreeMap::new();
    let mut there: Vec<u32> = Vec::new();
    for (i, step) in m.steps.iter().enumerate() {
        there.extend(&step.brings);
        let mut moments: Vec<f64> = vec![0.0, 1.0];
        for t in &step.tracks {
            for pair in t.keys.windows(2) {
                let part = |k: usize| k as f64 / at as f64;
                let moment = |k| pair[0].at + (pair[1].at - pair[0].at) * part(k);
                moments.extend((0..=at).map(moment));
            }
        }
        moments.sort_by(f64::total_cmp);
        moments.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        // What moves alike cannot meet.
        let track = |n: u32| step.tracks.iter().position(|t| t.nodes.contains(&n));
        let mut found: BTreeSet<(u32, u32)> = BTreeSet::new();
        for u in moments {
            let now = pose_at(&shown.scene, m, i, u);
            let mark = kernel.backend.arena_mark();
            let mut solids: BTreeMap<u32, Vec<(Handle, BBox)>> = BTreeMap::new();
            for n in &there {
                let pose = now.pose(*n).copied().unwrap_or(Pose::STILL);
                solids.insert(*n, kernel.standing(*n, &pose));
            }
            for (k, a) in there.iter().enumerate() {
                for b in &there[..k] {
                    let pair = (*a.min(b), *a.max(b));
                    if track(*a) == track(*b) || found.contains(&pair) {
                        continue;
                    }
                    let common = kernel.common(&solids[a], &solids[b]);
                    if common <= ALLOWED {
                        continue;
                    }
                    let seat = *seated.entry(pair).or_insert_with(|| {
                        let home = pose_at(&shown.scene, m, last, 1.0);
                        let [a, b] = [a, b].map(|n| {
                            let pose = home.pose(*n).copied().unwrap_or(Pose::STILL);
                            kernel.standing(*n, &pose)
                        });
                        kernel.common(&a, &b)
                    });
                    if common > seat + ALLOWED {
                        found.insert(pair);
                        out.push(format!(
                            "step {} at {u:.3}: `{}` and `{}` have {common:.2} mm³ in common \
                             ({seat:.2} in place)",
                            i + 1,
                            shown.name(*a),
                            shown.name(*b)
                        ));
                    }
                }
            }
            kernel.backend.arena_truncate(mark).unwrap();
        }
    }
    out
}

fn goes_through_nothing(design: &Path) {
    let shown = shown(design).expect("a design with an assembly");
    assert_eq!(flaws(&shown), Vec::<String>::new());
    let mut mounted = 0;
    for m in shown.mounted() {
        mounted += 1;
        assert_eq!(collisions(&shown, m, 2), Vec::<String>::new());
    }
    assert!(mounted > 0, "{:?}", shown.mountings);
}

macro_rules! ways {
    ($($name:ident: $design:expr;)*) => {
        /// Each a kind of way, moved as it is shown and measured against all that is there.
        mod nothing_goes_through_anything {
            use super::*;
            $(
                #[test]
                fn $name() {
                    goes_through_nothing(&$design);
                }
            )*
        }
    };
}

ways! {
    straight_and_bonded: example("glued_assembly.datum");
    a_screw_round_a_corner: fixture("mounting/under_the_roof.datum");
    a_tilted_screw: fixture("rigid_paths/tilted_screw.datum");
    a_path_with_turns: fixture("rigid_paths/key.datum");
    a_path_that_opens_a_gate: fixture("rigid_paths/latched_gate.datum");
    a_group_from_the_bench: fixture("rigid_paths/cartridge.datum");
    a_group_with_a_bolt: fixture("rigid_paths/bench_bolt.datum");
    a_carriage_along_its_path: example("path_rail_drive.datum");
    a_board_that_is_lowered: fixture("mounting/hung_board.datum");
    a_block_under_a_lifted_board: fixture("mounting/under_the_board.datum");
    a_lid_carried_home_by_its_rods: fixture("mounting/carried_group.datum");
    a_lid_that_waits_for_its_springs: fixture("spring_two_poses.datum");
    a_nut_from_the_side: example("panel_mount_nut.datum");
    a_nut_with_its_lid: fixture("hardware/gland_in_a_lid.datum");
    bolts_and_washers: example("bolted_assembly");
    a_bolt_before_its_cover: fixture("hardware/recessed_bolt_under_cover.datum");
    dovetails_and_bolts: example("dovetail_split_block.datum");
    printed_screws_in_a_lap: example("lap_dovetail_block.datum");
    a_chain_laid_into_its_track: example("stand_in_chain.datum");
}

/// A chain pulled in from an opening. Each link is proven past the machine by itself, and shown
/// so: that it hangs together with its neighbours before it is in the track is only in the words.
#[test]
fn a_chain_pulled_into_its_track() {
    let shown = shown(&fixture("mounting/threaded_chain.datum")).unwrap();
    assert_eq!(flaws(&shown), Vec::<String>::new());
    let m = shown.mounted().next().unwrap();
    let mut hit = collisions(&shown, m, 1);
    let link = |name: &str| matches!(name.as_bytes(), [b'a' | b'b', b'0'..=b'9']);
    hit.retain(|c| !c.split('`').skip(1).step_by(2).all(link));
    assert_eq!(hit, Vec::<String>::new());
}

/// The track goes over the carriage and rolls the pinion on it.
#[test]
fn a_track_over_its_carriage() {
    let design = std::fs::read_to_string(example("path_rail_drive.datum")).unwrap();
    let swapped = design.replace("assembly(t.part, carriage,", "assembly(carriage, t.part,");
    assert_ne!(design, swapped);
    let (_folder, design) = source(&swapped);
    goes_through_nothing(&design);
}

/// The measurement must be able to fail: the steps of `a_screw_round_a_corner` with one way bent.
#[test]
fn a_way_that_was_not_checked_is_noticed() {
    let shown = shown(&fixture("mounting/under_the_roof.datum")).unwrap();
    let good = shown.mounted().next().unwrap();
    let broken = |change: &dyn Fn(&mut Track)| {
        let mut m = good.clone();
        change(&mut m.steps[1].tracks[0]);
        collisions(&shown, &m, 1)
    };
    // Straight up through the roof, without the corner.
    let straight = broken(&|t| {
        let n = t.keys.len();
        for (i, key) in t.keys.iter_mut().enumerate() {
            key.pose.shift = [0.0, 0.0, 30.0 * (n - 1 - i) as f64 / (n - 1) as f64];
        }
    });
    assert!(
        straight.iter().any(|c| c.contains("`frame`")),
        "{straight:?}"
    );
    // Turned the wrong way round its flanks are in those of the hole.
    let backwards = broken(&|t| {
        t.keys.iter_mut().for_each(|k| {
            let [x, y, z, w] = k.pose.turn;
            k.pose.turn = [-x, -y, -z, w];
        });
    });
    assert!(!backwards.is_empty());
}

/// Pulled apart along these ways, what goes in first comes off last: the springs are under the
/// lid although it was put together before they came.
#[test]
fn the_ways_are_in_the_order_things_come_to_the_machine() {
    let shown = shown(&fixture("mounting/carried_group.datum")).unwrap();
    let m = shown.mounted().next().unwrap();
    let names: Vec<&str> = m.ways.iter().map(|w| shown.name(w.node)).collect();
    let order = [
        "base", "spring-1", "spring-2", "lid", "hanger", "rod1", "rod2",
    ];
    assert_eq!(names, order);
    let onto = m.ways[4].onto.map(|n| shown.name(n));
    assert_eq!(onto, Some("lid"));
}

#[test]
fn a_bolt_that_cannot_go_in_is_named() {
    let shown = shown(&fixture("hardware/bolt_under_roof.datum")).unwrap();
    let none = shown.mountings.assemblies[0].no_order.as_ref().unwrap();
    let stuck: Vec<&str> = none.stuck.iter().map(|n| shown.name(*n)).collect();
    let bolt = |n: &&str| n.starts_with("ISO 4762");
    assert!(stuck.iter().any(bolt), "{stuck:?}: {}", none.why);
    assert!(none.why.contains("cannot be put in"), "{}", none.why);
}

// ---------------------------------------------------------------------------
// Screws
// ---------------------------------------------------------------------------

/// How far a track goes along its turns, and how often it turns, right-handed about that way.
fn turns(track: &Track) -> (f64, f64) {
    let (mut along, mut turned) = (0.0, 0.0);
    for pair in track.keys.windows(2) {
        let [a, b] = [pair[0].pose, pair[1].pose];
        let turn = a.inverse().then(&b).turn;
        let sine = turn[..3].iter().map(|v| v * v).sum::<f64>().sqrt();
        if sine < 1e-9 {
            continue;
        }
        let sign = if turn[3] < 0.0 { -1.0 } else { 1.0 };
        let shift: [f64; 3] = std::array::from_fn(|k| b.shift[k] - a.shift[k]);
        let far = shift.iter().map(|v| v * v).sum::<f64>().sqrt();
        let axis: f64 = (0..3).map(|k| turn[k] * shift[k]).sum::<f64>() * sign;
        along += far;
        turned += 2.0 * sine.atan2(turn[3].abs()) / std::f64::consts::TAU * axis.signum();
    }
    (along, turned)
}

/// The step whose words begin so.
fn step<'a>(m: &'a Mounting, begins: &str) -> &'a Step {
    let mut steps = m.steps.iter();
    steps
        .find(|s| s.text.starts_with(begins))
        .unwrap_or_else(|| {
            let texts: Vec<&str> = m.steps.iter().map(|s| s.text.as_str()).collect();
            panic!("no step {begins:?} in {texts:#?}")
        })
}

#[test]
fn a_printed_screw_advances_by_its_pitch_with_every_turn() {
    // (M6 x 1, about 6 turns)
    let shown = shown(&fixture("mounting/under_the_roof.datum")).unwrap();
    let m = shown.mounted().next().unwrap();
    let screw = step(m, "Screw `bolt` into `frame` (M6 x 1, about 6 turns");
    let (along, turned) = turns(&screw.tracks[0]);
    assert!(
        (along - 6.0).abs() < 1e-6 && (turned - 6.0).abs() < 1e-6,
        "{along} {turned}"
    );
}

#[test]
fn a_bolt_advances_by_its_pitch_with_every_turn() {
    let shown = shown(&fixture("hardware/mixed_bolts.datum")).unwrap();
    let mut looked_at = BTreeSet::new();
    for m in shown.mounted() {
        for s in m.steps.iter().filter(|s| s.text.starts_with("Put in")) {
            // The ISO coarse pitch.
            let size = s.text.split(" M").nth(1).and_then(|t| t.split('x').next());
            let pitch = match size {
                Some("3") => 0.5,
                Some("4") => 0.7,
                Some("5") => 0.8,
                Some("6") => 1.0,
                other => panic!("{other:?} in {}", s.text),
            };
            for t in &s.tracks {
                let (along, turned) = turns(t);
                assert!(along > 1.0, "{} turns only for {along} mm", s.text);
                assert!(
                    (along - turned * pitch).abs() < 1e-6,
                    "{along} mm in {turned} turns"
                );
                looked_at.insert(size);
            }
        }
    }
    assert!(looked_at.len() > 1, "{looked_at:?}");
}
