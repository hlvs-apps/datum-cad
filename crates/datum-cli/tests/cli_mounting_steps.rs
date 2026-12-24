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
    decode_scene, pose_at, Answer, Explosion, Mounting, Mountings, Pose, Query, Scene, Standing,
    Step, Track, Units,
};

#[macro_use]
mod in_parts;
mod designs;
use designs::fixture;
use in_parts::check_part;

// The files and lines the child processes exchange with their parent, as the server compiles them.
#[expect(dead_code, reason = "only some of them are needed here")]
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
    let mut designs = in_parts::examples();
    designs.extend(designs::fixtures());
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
    if !shown.mountings.fits(&shown.scene) {
        out.push("the viewer would refuse it".to_string());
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
        out.extend(ways_apart(shown, m));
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
                let there = m.steps[..i].iter();
                let there = there.flat_map(|s| s.brings.iter().chain(&s.references));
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

/// Pulled apart, everything whose way is said to be checked has to leave the way it comes in the
/// steps, seen from what it goes onto.
fn ways_apart(shown: &Shown, m: &Mounting) -> Vec<String> {
    let mut out = Vec::new();
    let home = |n: u32| m.homes.iter().find(|h| h.node == n).map(|h| h.pose);
    // How far the middle of a body is from its place, and whether it stands turned.
    let away = |a: &datum_view_proto::Arrangement, n: u32| -> Option<([f64; 3], bool)> {
        let b = shown.scene.nodes[n as usize].bbox?;
        let middle: [f64; 3] = std::array::from_fn(|k| 0.5 * (b.min[k] + b.max[k]));
        let (home, now) = (home(n).unwrap_or(Pose::STILL), a.pose(n).copied());
        let now = now.unwrap_or(Pose::STILL);
        let turned = home.inverse().then(&now).turn[..3]
            .iter()
            .any(|v| v.abs() > 1e-6);
        let (p, q) = (now.point(middle), home.point(middle));
        Some((std::array::from_fn(|k| p[k] - q[k]), turned))
    };
    let checked = m.ways.iter().filter(|w| w.checked);
    for (w, leaves) in checked.filter_map(|w| Some((w, w.out?))) {
        let Some(comes) = m.steps.iter().position(|s| s.brings.contains(&w.node)) else {
            continue;
        };
        // A link of a chain waits beside the machine until the chain is over the track. (What it
        // carries is on it.)
        let carried = w.onto.is_some_and(|o| m.steps[comes].brings.contains(&o));
        let mut waits = m.steps[comes].text.starts_with("Snap the ") && !carried;
        // The last step but one: the last of some is the travel to the pose of the scene.
        let steps = m.steps.len() - usize::from(!m.homes.is_empty());
        'steps: for (i, step) in m.steps.iter().enumerate().take(steps).skip(comes) {
            let tracks = step.tracks.iter();
            let own = tracks.filter(|t| t.nodes.contains(&w.node));
            for u in own.flat_map(|t| t.keys.iter().map(|k| k.at)).chain([1.0]) {
                let now = pose_at(&shown.scene, m, i, u);
                let Some((own, _)) = away(&now, w.node) else {
                    break 'steps;
                };
                let there = |o: &u32| m.steps[..=i].iter().any(|s| s.brings.contains(o));
                let onto = w.onto.filter(there).and_then(|o| away(&now, o));
                let (onto, turned) = onto.unwrap_or_default();
                if turned {
                    break 'steps;
                }
                let at: [f64; 3] = std::array::from_fn(|k| own[k] - onto[k]);
                let far = 1e6;
                let end = std::array::from_fn(|k| w.first[k] + far * leaves[k]);
                let off = off_line(at, [0.0; 3], w.first).min(off_line(at, w.first, end));
                waits &= off > 1e-2 || at.iter().all(|v| v.abs() < 1.0);
                if off > 1e-2 && !waits {
                    out.push(format!(
                        "`{}` is said to leave by {:?} and then along {leaves:?}, but in step {} it \
                         comes past {at:?}",
                        shown.name(w.node),
                        w.first,
                        i + 1
                    ));
                    break 'steps;
                }
            }
            // Once it is in its place it has come all the way.
            let ended = pose_at(&shown.scene, m, i, 1.0);
            if away(&ended, w.node).is_none_or(|(d, _)| d.iter().all(|v| v.abs() < 1e-6)) {
                if waits {
                    out.push(format!("`{}` comes no way at all", shown.name(w.node)));
                }
                break;
            }
        }
    }
    out
}

/// How far `p` is from the line from `a` to `b`.
fn off_line(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let to = |q: [f64; 3]| -> [f64; 3] { std::array::from_fn(|k| q[k] - a[k]) };
    let dot = |u: [f64; 3], v: [f64; 3]| (0..3).map(|k| u[k] * v[k]).sum::<f64>();
    let (along, at) = (to(b), to(p));
    let t = (dot(at, along) / dot(along, along).max(1e-12)).clamp(0.0, 1.0);
    let off: [f64; 3] = std::array::from_fn(|k| at[k] - t * along[k]);
    dot(off, off).sqrt()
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
    a_carriage_with_a_plate_bolted_on: fixture("mounting/bolted_load.datum");
    a_carriage_with_a_bought_part: fixture("mounting/bought_on_a_carriage.datum");
    a_track_with_a_key_in_it: fixture("mounting/track_with_its_load.datum");
    a_carriage_with_a_carriage_on_it: fixture("mounting/carriage_on_a_carriage.datum");
    a_carriage_with_a_pinion_that_rolls: fixture("mounting/loaded_pinion.datum");
    a_board_that_is_lowered: fixture("mounting/hung_board.datum");
    a_block_under_a_lifted_board: fixture("mounting/under_the_board.datum");
    a_lid_carried_home_by_its_rods: fixture("mounting/carried_group.datum");
    a_lid_that_waits_for_its_springs: fixture("spring_two_poses.datum");
    a_nut_from_the_side: example("panel_mount_nut.datum");
    a_nut_through_a_slot: fixture("hardware/nut_through_a_slot.datum");
    a_nut_with_its_lid: fixture("hardware/gland_in_a_lid.datum");
    bolts_and_washers: example("bolted_assembly");
    a_bolt_before_its_cover: fixture("hardware/recessed_bolt_under_cover.datum");
    dovetails_and_bolts: example("dovetail_split_block.datum");
    printed_screws_in_a_lap: example("lap_dovetail_block.datum");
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

/// A chain is bent over its track out of the line it waited in, joint by joint and none of them
/// apart. Only the two ends of it go through each other, where the open joint snaps shut.
#[test]
fn a_chain_laid_into_its_track() {
    let shown = shown(&example("stand_in_chain.datum")).unwrap();
    assert_eq!(flaws(&shown), Vec::<String>::new());
    let m = shown.mounted().next().unwrap();
    let mut hit = collisions(&shown, m, 1);
    hit.retain(|c| !(c.contains("`a0`") && c.contains("`b7`")));
    assert_eq!(hit, Vec::<String>::new());
}

// Value: protects=two parts that only go onto a link of a chain together, and turned, are shown so: put
// together apart from the link, led onto it as one along the way that was found, and only then in the
// track with it, and the bolt that holds the pair to its link goes in once it is there; fails_when=the way
// of the pair is lost and both are on their link from the start, or it is put together where it ends up,
// inside the walls round it, or its bolt is tightened before the pair is on the link; why_new=a unit went to
// the machine alone; seam=none; no_claim=that the chain is snapped together after its links are loaded
#[test]
fn a_pair_goes_onto_its_link_as_one() {
    // The cartridge of `rigid_paths`, its frame on the link `b3`.
    let frame = "    let m = cylinder(1mm, 1mm, datum_z());
    let up = j.mover_top + 5.5mm;
    let floor = move(box(12mm, 12mm, 3mm), -6mm, -6mm, -2mm);
    let roof = move(box(12mm, 12mm, 2.5mm), -6mm, -6mm, 4.5mm);
    let left = move(box(1mm, 12mm, 8mm), -6mm, -6mm, -1.5mm);
    let right = move(box(1mm, 12mm, 8mm), 5mm, -6mm, -1.5mm);
    let back = move(box(12mm, 1mm, 8mm), -6mm, -6mm, -1.5mm);
    let face_a = move(box(4.75mm, 1mm, 8mm), -6mm, 5mm, -1.5mm);
    let face_b = move(box(4.75mm, 1mm, 8mm), 1.25mm, 5mm, -1.5mm);
    let bolted = move(rotate(m, 1, 0, 0, 90deg), 1.6mm, -1mm, 2.75mm);
    let through = move(rotate(cylinder(2.2mm, 8mm, datum_z()), 1, 0, 0, 90deg), 1.6mm, -1mm, 2.75mm);
    let thread = move(rotate(cylinder(1.6mm, 4mm, datum_z()), 1, 0, 0, 90deg), 1.6mm, 2mm, 2.75mm);
    let walls = fuse(floor, roof, left, right, cut(back, through), face_a, face_b);
    let b3 = fuse(raw, move(walls, 13mm, 0mm, up));
    let hole = fuse(cylinder(1.25mm, 8mm, datum_z()), thread);
    let capsule = move(cut(move(box(5mm, 2mm, 3.1mm), -2.5mm, -1mm, 1.2mm), hole), 13mm, 0mm, up);
    let held = move(bolted, 13mm, 0mm, up);
    bolt(provide(capsule.bolt, Seat { d: 2mm }, held), provide(b3.bolt, Seat { d: 2mm }, held), cap_screw(M2, 6));
    let pin = move(cylinder(1.1mm, 3.1mm, datum_z()), 13mm, 0mm, up + 1.2mm);
    let at = move(m, 13mm, 0mm, up);
    glue(provide(b3.capsule, Seat { d: 1mm }, at), provide(capsule.b3, Seat { d: 1mm }, at));
    glue(provide(capsule.pin, Seat { d: 1mm }, at), provide(pin.capsule, Seat { d: 1mm }, at));
    let track = base(";
    let edits = [
        ("let (b3, b3r, b3f) =", "let (raw, b3r, b3f) ="),
        ("    let track = base(", frame),
        (
            "b5, a6, b7);\n    chain.material",
            "b5, a6, b7, capsule, pin);\n    chain.material",
        ),
    ];
    let chain = std::fs::read_to_string(example("stand_in_chain.datum")).unwrap();
    let design = edits.iter().fold(chain, |src, (from, to)| {
        assert!(src.contains(from), "the example changed: {from}");
        src.replacen(from, to, 1)
    });
    let (_folder, design) = source(&design);
    let shown = shown(&design).unwrap();
    assert_eq!(flaws(&shown), Vec::<String>::new());
    let m = shown.mounted().next().unwrap();
    let at = |what: &str| m.steps.iter().position(|s| s.text.contains(what));
    let step = |what: &str| at(what).unwrap_or_else(|| panic!("no {what}"));
    let begun = step("Pre-assemble `capsule`, `pin` on their own");
    let led = step("Guide the pre-assembled group (`capsule` with 1 more part(s)) as one unit");
    let bolted = step("Put in 1 x ISO 4762 M2x6");
    let laid = step("the open chain into its track");
    assert!(
        begun < led && led < bolted && bolted < laid,
        "{begun}, {led}, {bolted}, {laid}"
    );
    let own = |i: usize| {
        m.steps[i]
            .brings
            .iter()
            .map(|n| shown.name(*n))
            .collect::<Vec<_>>()
    };
    assert_eq!(
        [own(begun), own(begun + 1), own(led)],
        [vec!["capsule"], vec!["pin"], vec![]]
    );
    // Apart from the link until then, on it from then on.
    let node = |name: &str| {
        let mut all = m.steps.iter().flat_map(|s| &s.brings);
        *all.find(|n| shown.name(**n) == name).unwrap()
    };
    let [link, capsule, pin] = ["b3", "capsule", "pin"].map(node);
    let pose = |i: usize, n: u32| {
        let now = pose_at(&shown.scene, m, i, 1.0);
        now.pose(n).copied().unwrap_or(Pose::STILL)
    };
    let off = |i: usize, n: u32| {
        let [a, b] = [link, n].map(|n| pose(i, n).point([0.0; 3]));
        (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f64::max)
    };
    for n in [capsule, pin] {
        assert!(off(begun + 1, n) > 5.0, "{}", off(begun + 1, n));
        for i in led..=laid {
            assert!(off(i, n) < 1e-6, "step {}: {}", i + 1, off(i, n));
        }
    }
    let mut hit = collisions(&shown, m, 2);
    hit.retain(|c| !(c.contains("`a0`") && c.contains("`b7`")));
    assert_eq!(hit, Vec::<String>::new());
}

/// Until the chain goes in it is where its words say: in a straight line beside the machine, link
/// after link, each clear of the others and of all that is there.
#[test]
fn a_chain_waits_in_a_straight_line_beside_the_machine() {
    let designs = [
        fixture("mounting/threaded_chain.datum"),
        fixture("mounting/bolted_chain.datum"),
        example("stand_in_chain.datum"),
    ];
    std::thread::scope(|s| {
        for design in &designs {
            s.spawn(|| waits_in_a_line(&shown(design).unwrap()));
        }
    });
}

fn waits_in_a_line(shown: &Shown) {
    let m = shown.mounted().next().unwrap();
    let at = |what: &str| m.steps.iter().position(|s| s.text.contains(what)).unwrap();
    let snapped = at("in a straight line beside the machine");
    let laid = at("the open chain into its track");
    let mut kernel = Kernel::of(shown, m);
    let pose = |i: usize, n: u32| {
        let now = pose_at(&shown.scene, m, i, 1.0);
        now.pose(n).copied().unwrap_or(Pose::STILL)
    };

    // From one link to the next it is always as far, and the same way.
    let is_link = |n: &&u32| matches!(shown.name(**n).as_bytes(), [b'a' | b'b', b'0'..=b'9']);
    let links = m.steps[snapped].brings.iter().filter(is_link);
    let middles: Vec<[f64; 2]> = links
        .map(|n| {
            let own = kernel.standing(*n, &pose(snapped, *n));
            let b = own.iter().map(|b| b.1).reduce(joined).unwrap();
            std::array::from_fn(|k| 0.5 * (b.min[k] + b.max[k]))
        })
        .collect();
    assert_eq!(middles.len(), 8);
    let to = |p: &[[f64; 2]]| [p[1][0] - p[0][0], p[1][1] - p[0][1]];
    let [x, y] = to(&middles[..2]);
    let pitch = x.hypot(y);
    assert!(pitch > 20.0, "{middles:?}");
    for pair in middles.windows(2).map(to) {
        let off = (pair[0] - x).hypot(pair[1] - y);
        assert!(off < 0.05, "{off}: {middles:?}");
    }

    let across = [-y / pitch, x / pitch];
    for i in snapped..laid {
        let brings = |steps: &[Step]| -> Vec<u32> {
            let brings = steps.iter().flat_map(|s| &s.brings);
            brings.copied().collect()
        };
        let (machine, chain) = (brings(&m.steps[..snapped]), brings(&m.steps[snapped..=i]));
        // The machine is on one side of the line.
        let ends = |nodes: &[u32]| {
            let corners = nodes.iter().flat_map(|n| shown.corners(*n, pose(i, *n)));
            let across = corners.map(|p| p[0] * across[0] + p[1] * across[1]);
            across.fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], v| {
                [a.min(v), b.max(v)]
            })
        };
        let ([a, b], [c, d]) = (ends(&machine), ends(&chain));
        assert!(b < c || d < a, "step {}: {:?}", i + 1, [a, b, c, d]);
        let solids: Vec<_> = (chain.iter())
            .map(|n| (*n, kernel.standing(*n, &pose(i, *n))))
            .collect();
        for (k, (a, one)) in solids.iter().enumerate() {
            for (b, other) in &solids[..k] {
                // (A bolt is in the thread it is modelled without.)
                let bolt = [a, b].iter().any(|n| shown.name(**n).starts_with("ISO"));
                let common = kernel.common(one, other);
                assert!(
                    common <= ALLOWED || bolt,
                    "step {}: `{}` and `{}` have {common:.2} mm³ in common",
                    i + 1,
                    shown.name(*a),
                    shown.name(*b)
                );
            }
        }
    }
}

fn joined(a: BBox, b: BBox) -> BBox {
    BBox {
        min: std::array::from_fn(|k| a.min[k].min(b.min[k])),
        max: std::array::from_fn(|k| a.max[k].max(b.max[k])),
    }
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

/// The nodes of a step's tracks that move, by track.
fn moved(shown: &Shown, step: &Step) -> Vec<Vec<String>> {
    let moves = step.tracks.iter().filter(|t| t.keys.len() > 1);
    let names = |t: &Track| {
        let mut names: Vec<String> = t.nodes.iter().map(|n| shown.name(*n).into()).collect();
        names.sort();
        names
    };
    moves.map(names).collect()
}

/// The bolt between a carriage and its load goes in on the bench, and then all of the unit runs
/// along the path as one body. One that holds a bought part goes in when the carriage is there, and
/// so does not move with it.
#[test]
fn a_unit_is_threaded_with_the_bolts_between_its_parts() {
    let shown_steps = |name: &str| {
        let shown = shown(&fixture(name)).unwrap();
        assert_eq!(flaws(&shown), Vec::<String>::new());
        let m = shown.mounted().next().unwrap().clone();
        (shown, m)
    };
    let at = |m: &Mounting, begins: &str| {
        let mut steps = m.steps.iter();
        steps
            .position(|s| s.text.contains(begins))
            .unwrap_or_else(|| panic!("no {begins:?} in {:#?}", m.steps))
    };
    let (shown, m) = shown_steps("mounting/bolted_load.datum");
    let (bolt, run) = (
        at(&m, "Put in 1 x ISO 4762 M3x6"),
        at(&m, "Thread `carriage`"),
    );
    assert!(bolt < run, "{:#?}", m.steps);
    assert_eq!(
        moved(&shown, &m.steps[run]),
        [["ISO 4762 M3x6", "carriage", "plate"]]
    );
    let (shown, m) = shown_steps("mounting/bought_on_a_carriage.datum");
    let (bolt, run) = (
        at(&m, "Put in 1 x ISO 4762 M3x6"),
        at(&m, "Thread `carriage`"),
    );
    assert!(run < bolt, "{:#?}", m.steps);
    assert_eq!(
        moved(&shown, &m.steps[run]),
        [["carriage", "horn", "servo"]]
    );
    assert_eq!(moved(&shown, &m.steps[bolt]), [["ISO 4762 M3x6"]]);
    // A pinion on the unit turns as the rack rolls it.
    let (shown, m) = shown_steps("mounting/loaded_pinion.datum");
    let run = &m.steps[at(&m, "Thread `carriage`")];
    assert_eq!(moved(&shown, run), [["carriage"], ["pinion"]]);
}

/// A fixture with other lines, each of which is in it once.
fn changed(name: &str, lines: &[(&str, &str)]) -> (tempfile::TempDir, PathBuf) {
    let text = std::fs::read_to_string(fixture(name)).unwrap();
    source(&lines.iter().fold(text, |text, (from, to)| {
        assert_eq!(text.matches(from).count(), 1, "{from}");
        text.replace(from, to)
    }))
}

/// How a reference is seen at the beginning and the end of every step: where it stands, if at all.
/// It is never what the step is about.
fn seen(shown: &Shown, m: &Mounting, reference: &str) -> Vec<[Option<Pose>; 2]> {
    // (The same in another assembly has a number after its name.)
    let is_it = |n: &&u32| shown.name(**n).starts_with(reference);
    let mut all = shown.scene.assemblies.iter();
    let own = all.find(|a| a.node == m.assembly).unwrap();
    let node = *own.references.iter().find(is_it).unwrap();
    let at = |i: usize, u: f64| {
        let now = pose_at(&shown.scene, m, i, u);
        assert!(!now.marked.contains(&node), "step {}", i + 1);
        let there = !now.hidden.contains(&node);
        there.then(|| now.pose(node).copied().unwrap_or(Pose::STILL))
    };
    (0..m.steps.len())
        .map(|i| [at(i, 0.0), at(i, 1.0)])
        .collect()
}

/// Bolts go into a field and a horn is bonded to a servo, and one sees both from then on although no
/// step brings them: the field where the machine stands, the servo on its carriage, on the bench too
/// and on the way to the machine.
#[test]
fn what_is_not_mounted_is_there_once_something_is_fixed_to_it() {
    let roof = "move(box(60mm, 60mm, 5mm), -60mm, 10mm, 12.5mm)";
    let above = "cylinder(10mm, 9mm, datum_z())";
    let open = format!(
        "cut({roof}, fuse(move({above}, -36mm, 40mm, 10mm), move({above}, -24mm, 40mm, 10mm)))"
    );
    let (_folder, key) = changed("rigid_paths/bolted_key.datum", &[(roof, &open)]);
    let (key, servo) = std::thread::scope(|s| {
        let key = s.spawn(|| shown(&key).unwrap());
        let servo = shown(&fixture("mounting/bought_on_a_carriage.datum")).unwrap();
        (key.join().unwrap(), servo)
    });
    assert_eq!(flaws(&key), Vec::<String>::new());
    let m = key.mounted().next().unwrap();
    let bolts = m.steps.iter().position(|s| s.text.contains("to `field`"));
    let field = seen(&key, m, "field");
    for (i, at) in field.iter().enumerate() {
        let wanted = (i >= bolts.unwrap()).then_some(Pose::STILL);
        assert_eq!(*at, [wanted; 2], "step {}", i + 1);
    }
    assert!(field[0][0].is_none(), "{:#?}", m.steps);

    assert_eq!(flaws(&servo), Vec::<String>::new());
    let m = servo.mounted().next().unwrap();
    let is_carriage = |w: &&datum_view_proto::Way| servo.name(w.node) == "carriage";
    let carriage = m.ways.iter().find(is_carriage).unwrap().node;
    let at = seen(&servo, m, "servo");
    let on = |begins: &str| {
        m.steps
            .iter()
            .position(|s| s.text.contains(begins))
            .unwrap()
    };
    let (first, horn, run) = (
        on("start with `carriage`"),
        on("Bond `horn` to `servo`"),
        on("Thread `carriage`"),
    );
    assert!(first < horn && horn < run && at[first - 1][1].is_none());
    for (i, ends) in at.iter().enumerate().skip(first) {
        for (u, servo_at) in [0.0, 1.0].into_iter().zip(ends) {
            let now = pose_at(&servo.scene, m, i, u);
            let carriage = now.pose(carriage).copied().unwrap_or(Pose::STILL);
            assert_eq!(*servo_at, Some(carriage), "step {} at {u}", i + 1);
        }
    }
    assert!(!at[horn][0].unwrap().is_still() && at[run][1].unwrap().is_still());
}

/// The machine is put together in another pose than the second one it is emitted in, and a gauge is
/// bolted to the lid, which is at another place there: the gauge is with the lid when its bolt goes
/// in, and travels with it. One that no step names stands on a tab that travels, and has no part in
/// that.
#[test]
fn a_reference_on_a_part_that_travels_goes_along() {
    let gauge = "move(box(4mm, 4mm, 2mm), 28mm, 2mm, 4mm + pick(at, 0mm, 2mm))";
    let mark = "30mm, 4mm, 3mm)";
    let attach = "    attach(provide(base.gauge, Seat { d: 1mm }, mark), provide(gauge.base, Seat { d: 1mm }, mark));\n";
    let lid = "move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm)";
    let tapped = format!("cut({lid}, move(cylinder(1.6mm, 5mm, datum_z()), 30mm, 4mm, 14mm))");
    let bolted = [
        (lid, tapped.as_str()),
        (gauge, "cut(move(box(5mm, 5mm, 2mm), 27.5mm, 1.5mm, 18mm), move(cylinder(2.4mm, 5mm, datum_z()), 30mm, 4mm, 17mm))"),
        (mark, "30mm, 4mm, 18mm)"),
        (attach, "    bolt(provide(lid.gauge, Seat { d: 2mm }, mark), provide(gauge.lid, Seat { d: 2mm }, mark), cap_screw(M2, 5));\n"),
    ];
    let tab = "    glue(tab_on_lid, tab_foot);\n";
    let on_the_tab = format!("{tab}{}", attach.replace("base", "tab"));
    let attached = [
        (gauge, "move(box(4mm, 4mm, 2mm), 28mm, 24mm, 20mm)"),
        (mark, "30mm, 26mm, 20mm)"),
        (attach, ""),
        (tab, on_the_tab.as_str()),
    ];
    for (lines, named) in [(bolted, true), (attached, false)] {
        let (_folder, design) = changed("spring_two_poses.datum", &lines);
        let shown = shown(&design).unwrap();
        assert_eq!(flaws(&shown), Vec::<String>::new());
        let pressed = shown.mounted().find(|m| !m.homes.is_empty()).unwrap();
        let at = seen(&shown, pressed, "gauge");
        let last = at.len() - 1;
        let lid = pressed.homes[0].pose;
        assert!(!lid.is_still());
        assert_eq!(at[0], [None; 2]);
        assert_eq!(at[last], [named.then_some(lid), Some(Pose::STILL)]);
    }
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

/// Lid, gland and nut were put together before they went onto the tub. Pulled apart the nut is below
/// the lid it was turned on under, not below the floor of the tub; the bolts, which came later, are
/// above all of it.
#[test]
fn what_was_put_on_the_lid_on_the_bench_comes_off_it_above_the_tub() {
    let shown = shown(&fixture("hardware/gland_in_a_lid.datum")).unwrap();
    let m = shown.mounted().next().unwrap();
    let bench: Vec<(&str, Option<&str>)> = (m.ways.iter())
        .map(|w| (shown.name(w.node), w.bench.map(|b| shown.name(b))))
        .collect();
    let bolt = |name: &&(&str, Option<&str>)| name.0.starts_with("ISO 4762");
    assert_eq!(
        bench[..4],
        [
            ("tub", None),
            ("lid", None),
            ("gland", Some("lid")),
            ("gland nut", Some("lid"))
        ]
    );
    assert_eq!(bench.iter().filter(bolt).count(), 4);
    assert!(bench[4..].iter().all(|b| b.1.is_none()), "{bench:?}");

    let known = Some(&shown.mountings);
    let e = Explosion::new(&shown.scene, known, Units::Parts, 1.0, &|_| true);
    assert_eq!(e.standing, Standing::Proven);
    let apart = e.at(1.0);
    let heights = |name: &str| -> [f64; 2] {
        let own = m.ways.iter().find(|w| shown.name(w.node) == name).unwrap();
        let pose = apart.pose(own.node).copied().unwrap_or(Pose::STILL);
        let up = shown.corners(own.node, pose).into_iter().map(|p| p[2]);
        up.fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], z| {
            [a.min(z), b.max(z)]
        })
    };
    for above in ["gland", "ISO 4762 M3x10"] {
        let all = ["tub", "gland nut", "lid", above].map(heights);
        assert!(all.windows(2).all(|p| p[0][1] < p[1][0]), "{all:?}");
    }
}

/// A board that is lowered onto its peg in the end comes off it first, and out sideways then.
/// Under a roof that takes one leg more than an explosion shows, so it does not say it is checked.
#[test]
fn a_part_that_goes_in_lifted_is_lifted_out() {
    let board = |name: &str| {
        let shown = shown(&fixture(name)).unwrap();
        let m = shown.mounted().next().unwrap();
        let is_board = |w: &&datum_view_proto::Way| shown.name(w.node) == "board";
        *m.ways.iter().find(is_board).unwrap()
    };
    let hung = board("mounting/hung_board.datum");
    let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-6);
    assert!(near(hung.first, [0.0, 0.0, 3.0]), "{hung:?}");
    assert!(near(hung.out.unwrap(), [1.0, 0.0, 0.0]), "{hung:?}");
    assert!(hung.checked);
    let under = board("mounting/under_the_board.datum");
    assert!(!under.checked, "{under:?}");
}

/// A table and a rail bolted to it, what the machine stands on: neither is mounted, and the bolt
/// between them is not either.
#[test]
fn a_bolt_between_two_references_stands_there_like_they_do() {
    let (_folder, design) = source(
        "\
struct Hole { d: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let plate = box(40mm, 40mm, 5mm);
    let lid = move(box(20mm, 20mm, 3mm), 10mm, 10mm, 5mm);
    let on = move(m, 20mm, 20mm, 5mm);
    glue(provide(plate.b, Hole { d: 1mm }, on), provide(lid.b, Hole { d: 1mm }, on));
    let hole = move(cylinder(2.5mm, 30mm, z), 100mm, 20mm, -9mm);
    let table = reference(cut(move(box(200mm, 100mm, 10mm), -20mm, -20mm, -10mm), hole));
    let wide = move(cylinder(3.4mm, 30mm, z), 100mm, 20mm, -9mm);
    let rail = reference(cut(move(box(40mm, 20mm, 5mm), 80mm, 10mm, 0mm), wide));
    attach(provide(plate.f, Hole { d: 1mm }, m), provide(table.f, Hole { d: 1mm }, m));
    let at = move(m, 100mm, 20mm, 0mm);
    bolt(provide(table.a, Hole { d: 3mm }, at), provide(rail.a, Hole { d: 3mm }, at), cap_screw(M3, 10));
    emit assembly(plate, lid, table, rail);
}
",
    );
    let shown = shown(&design).unwrap();
    assert_eq!(flaws(&shown), Vec::<String>::new());
    assert_eq!(shown.mounted().count(), 1);
    let standing = shown.scene.assemblies[0].references.iter();
    let standing: Vec<&str> = standing.map(|n| shown.name(*n)).collect();
    assert_eq!(standing, ["table", "rail", "ISO 4762 M3x10"]);
}

// Value: protects=the viewer shows the step of a bought part that has to go on after the part it is on, as
// `datum assembly` lists it; fails_when=every reference is taken out of the order there (the sled alone goes
// in, and nothing says how the servo gets onto it); why_new=a bought part had no step; seam=none
#[test]
fn a_bought_part_that_goes_on_later_has_its_step() {
    let (_folder, design) = source(
        "\
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let mouth = move(box(41mm, 30mm, 12mm), -1mm, 5mm, 5mm);
    let room = move(box(35mm, 30mm, 30mm), 40mm, 5mm, 5mm);
    let tunnel = cut(box(80mm, 40mm, 45mm), fuse(mouth, room, move(box(12mm, 12mm, 30mm), 59mm, 14mm, 30mm)));
    let sled = move(box(20mm, 20mm, 6mm), 55mm, 10mm, 5mm);
    let servo = reference(move(box(10mm, 10mm, 12mm), 60mm, 15mm, 11mm));
    let back = move(rotate(m, 0, 1, 0, 90deg), 75mm, 20mm, 8mm);
    glue(provide(tunnel.back, Seat { d: 1mm }, back), provide(sled.back, Seat { d: 1mm }, back));
    let top = move(m, 65mm, 20mm, 11mm);
    glue(provide(sled.top, Seat { d: 1mm }, top), provide(servo.foot, Seat { d: 1mm }, top));
    emit assembly(tunnel, sled, servo);
}
",
    );
    let shown = shown(&design).unwrap();
    assert_eq!(flaws(&shown), Vec::<String>::new());
    let m = shown.mounted().next().unwrap();
    let of = |s: &Step| s.brings.iter().map(|n| shown.name(*n)).collect::<Vec<_>>();
    let brings: Vec<_> = m.steps.iter().map(of).collect();
    assert_eq!(brings, [vec!["tunnel"], vec!["sled"], vec![]]);
    let says = "Bond `servo` to `sled` with adhesive, moving down (−Z).";
    assert_eq!(m.steps[2].text, says);
    // It comes down onto the sled in its own step.
    let at = seen(&shown, m, "servo");
    assert_eq!((at[0], at[1]), ([None; 2], [None; 2]));
    let [begins, ends] = at[2].map(|p| p.expect("the servo"));
    assert!(
        begins.shift[2] > 1.0 && ends.is_still(),
        "{begins:?}, {ends:?}"
    );
}

/// Without located connectors the search stacks a reference like a part, and `datum assembly` says
/// so. It is mounted no more than anywhere else: it is there with the bolts into it, or in the end.
#[test]
fn a_reference_in_a_stack_is_not_mounted() {
    let design = |main: &str| {
        source(&format!(
            "\
struct Hole {{ d: Length }}
fn ring(h: Length, hole: Length) -> Solid {{
    let body = bore_hole(cylinder(60mm, h, datum_z()), hole, datum_z());
    provide(body.a, Hole {{ d: 8mm }});
    provide(body.b, Hole {{ d: 8mm }});
    return body;
}}
fn main() {{
    process fdm;
    let plate = box(20mm, 20mm, 5mm);
    let post = move(box(5mm, 5mm, 9mm), 5mm, 5mm, 5mm);
    let stone = reference(move(box(8mm, 8mm, 8mm), 40mm, 0mm, 0mm));
    let mast = move(box(5mm, 5mm, 9mm), 50mm, 0mm, 0mm);
    let foot = ring(10mm, 8mm);
    let field = reference(ring(6mm, 8mm));
    let wall = reference(ring(6mm, 40mm));
    {main}
}}
"
        ))
    };
    let bolted = "\
    bolt(foot.a, field.a, cap_screw(M8, 40));
    bolt(foot.b, field.b, cap_screw(M8, 40));";
    let walled = "\
    bolt(field.a, wall.a, cap_screw(M8, 25));
    bolt(field.b, wall.b, cap_screw(M8, 25));";
    let on_field = format!("{bolted}\n    emit assembly(foot, field, mast);");
    let on_both = format!("{bolted}\n{walled}\n    emit assembly(foot, field, wall);");
    let bolts = &["ISO 4762 M8x40", "ISO 4762 M8x40-2"][..];
    let one = |name: &'static [&str; 1]| &name[..];
    // What the steps bring, and whether the second one bolts something to the reference.
    let cases = [
        (
            "emit union(plate, stone, post);",
            vec![one(&["plate"]), one(&["post"])],
            vec![("stone", false)],
        ),
        (
            &on_field,
            vec![one(&["foot"]), bolts, one(&["mast"])],
            vec![("field", true)],
        ),
        // (Nobody puts in the bolts between the two.)
        (
            &on_both,
            vec![one(&["foot"]), bolts],
            vec![("field", true), ("wall", false)],
        ),
        // The first one is the base, whatever it is.
        (
            "emit union(stone, post);",
            vec![one(&["stone"]), one(&["post"])],
            vec![],
        ),
    ];
    for (main, brings, references) in cases {
        let (folder, design) = design(main);
        let shown = shown(&design).unwrap();
        assert_eq!(flaws(&shown), Vec::<String>::new(), "{main}");
        let m = shown.mounted().next().unwrap();
        let of = |s: &Step| s.brings.iter().map(|n| shown.name(*n)).collect::<Vec<_>>();
        assert_eq!(m.steps.iter().map(of).collect::<Vec<_>>(), brings, "{main}");
        for (name, bolted) in references {
            let mut wanted = vec![[None; 2]; m.steps.len()];
            match bolted {
                true => wanted[1..].fill([Some(Pose::STILL); 2]),
                false => wanted[m.steps.len() - 1][1] = Some(Pose::STILL),
            }
            assert_eq!(seen(&shown, m, name), wanted, "{main}: {name}");
        }
        let sheet = folder.path().join("sheet.svg");
        let mut draw = datum("draw");
        draw.arg(&design).args(["--exploded", "-o"]).arg(&sheet);
        let drawn = draw.output().unwrap();
        assert!(drawn.status.success(), "{main}: {}", said(&drawn.stderr));
        let sheet = std::fs::read_to_string(sheet).unwrap();
        assert!(sheet.contains("mounting order proven"), "{main}");
    }
    let (_folder, alone) = design("emit union(plate, stone);");
    assert!(shown(&alone).is_none());
}

#[test]
fn only_what_was_looked_at_is_called_checked() {
    let said = |design: &Path| {
        let shown = shown(design).unwrap();
        let m = shown.mounted().next().unwrap().clone();
        (m.checked.join(", "), m.not_checked.join(", "))
    };
    // A nut has no tool in the search.
    let (checked, _) = said(&example("panel_mount_nut.datum"));
    assert_eq!(checked, "the way in of every part, of every bolt and nut");
    let (checked, not) = said(&example("dovetail_split_block.datum"));
    assert!(checked.ends_with("room for the tools"), "{checked}");
    assert_eq!(not, "joints, loads, motion");
    // Nobody knows where the holes of these bolts are.
    let (_, not) = said(&example("bolted_assembly"));
    assert!(
        not.ends_with("the holes of bolts without a position"),
        "{not}"
    );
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

/// A nut that waits in its room for its part has no thread to turn on yet.
#[test]
fn a_nut_that_goes_in_before_its_part_is_not_turned() {
    let (_folder, design) = source(
        "\
struct Panel { d: Length, t: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let hole = move(cylinder(10.6mm, 10mm, z), 0mm, 0mm, 23mm);
    let room = move(cylinder(22mm, 12mm, z), 0mm, 0mm, 15mm);
    let window = move(box(31mm, 21mm, 12mm), 0mm, -10.5mm, 15mm);
    let bore = move(cylinder(14mm, 30mm, z), 0mm, 0mm, -5mm);
    let block = cut(move(box(60mm, 40mm, 30mm), -30mm, -20mm, 0mm), fuse(hole, room, window, bore));
    let socket = fuse(cylinder(18mm, 3mm, z), move(cylinder(10mm, 25mm, z), 0mm, 0mm, -25mm));
    let seat = move(cylinder(2mm, 1mm, z), 0mm, 0mm, 30mm);
    panel_mount(provide(block.hole, Panel { d: 10.6mm, t: 3mm }, seat),
                provide(socket.flange, Panel { d: 10.6mm, t: 3mm }, socket), hex_nut(M10));
    emit assembly(block, socket);
}
",
    );
    let shown = shown(&design).unwrap();
    assert_eq!(flaws(&shown), Vec::<String>::new());
    let m = shown.mounted().next().unwrap();
    let nut = step(m, "Put the nut `ISO 4032 M10` in its place behind `block`");
    assert_eq!(turns(&nut.tracks[0]), (0.0, 0.0));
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
