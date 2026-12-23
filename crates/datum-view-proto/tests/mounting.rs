//! Where the bodies stand during the steps of a mounting and when an assembly is pulled apart.

use datum_view_proto::*;

const UP: [f64; 3] = [0.0, 0.0, 1.0];

/// A body or group with its box; `parent` is the group it is in.
fn node(parent: Option<u32>, role: NodeRole, name: &str, bbox: Option<[[f64; 3]; 2]>) -> Node {
    Node {
        parent,
        role,
        name: name.into(),
        kind: "box".into(),
        source: None,
        chain: Vec::new(),
        copy: None,
        bbox: bbox.map(|[min, max]| BBox { min, max }),
    }
}

fn way(node: u32, onto: impl Into<Option<u32>>, out: impl Into<Option<[f64; 3]>>) -> Way {
    Way {
        node,
        onto: onto.into(),
        out: out.into(),
        ..Way::default()
    }
}

/// A plate; on it a frame and in that a wheel, which are a group with the bolt between them; a lid
/// over all, with a bolt into the plate; and the table it all stands on.
///
/// ```text
/// 0 machine            1 plate
///                      2 head        3 frame   4 wheel   5 bolt (listed beside the group)
///                      6 lid         7 lid bolt          8 table (a reference)
/// ```
fn machine() -> Scene {
    let part = |parent, name, bbox| node(Some(parent), NodeRole::Part, name, Some(bbox));
    Scene {
        generation: 3,
        nodes: vec![
            node(None, NodeRole::Group, "machine", None),
            part(0, "plate", [[0.0, 0.0, 0.0], [100.0, 60.0, 5.0]]),
            node(Some(0), NodeRole::Group, "head", None),
            part(2, "frame", [[10.0, 10.0, 5.0], [50.0, 50.0, 30.0]]),
            part(2, "wheel", [[20.0, 20.0, 10.0], [40.0, 40.0, 20.0]]),
            part(0, "bolt", [[28.0, 28.0, 8.0], [32.0, 32.0, 24.0]]),
            part(0, "lid", [[0.0, 0.0, 30.0], [100.0, 60.0, 33.0]]),
            part(0, "lid bolt", [[80.0, 30.0, 0.0], [84.0, 34.0, 37.0]]),
            part(0, "table", [[-500.0, -500.0, -20.0], [500.0, 500.0, 200.0]]),
        ],
        assemblies: vec![Assembly {
            node: 0,
            ways: vec![
                way(1, None, None),
                way(3, 1, UP),
                way(4, 3, [0.0, -1.0, 0.0]),
                way(5, 4, UP),
                way(6, 3, UP),
                way(7, 6, UP),
            ],
            groups: vec![Group {
                node: 2,
                bodies: vec![3, 4, 5],
            }],
            references: vec![8],
        }],
        ..Scene::default()
    }
}

fn key(at: f64, pose: Pose) -> Key {
    Key { at, pose }
}

fn shift(x: f64, y: f64, z: f64) -> Pose {
    Pose::shifted([x, y, z])
}

fn slide(nodes: &[u32], from: Pose) -> Track {
    Track {
        nodes: nodes.into(),
        pivot: [0.0; 3],
        keys: vec![key(0.0, from), key(1.0, Pose::STILL)],
    }
}

fn step(text: &str, brings: &[u32], tracks: Vec<Track>) -> Step {
    Step {
        text: text.into(),
        brings: brings.into(),
        tracks,
        ..Step::default()
    }
}

/// Five turns with a pitch of 2 mm.
fn screwed(node: u32, pivot: [f64; 3]) -> Track {
    let keys = (0..=20).map(|i| {
        let left = 1.0 - f64::from(i) / 20.0;
        let turned = Pose::turned([0.0, 0.0, -left * 5.0 * std::f64::consts::TAU]);
        let pose = Pose {
            shift: [0.0, 0.0, 10.0 * left],
            ..turned
        };
        key(f64::from(i) / 20.0, pose)
    });
    Track {
        nodes: vec![node],
        pivot,
        keys: keys.collect(),
    }
}

/// The lid is mounted 8 mm higher, on its guides, and lowered at the end.
fn proven() -> Mountings {
    let high = shift(0.0, 0.0, 8.0);
    let checked = |w: Way| Way { checked: true, ..w };
    let ways = &machine().assemblies[0].ways;
    let moved = |node| Moved { node, pose: high };
    Mountings {
        nodes: 9,
        assemblies: vec![Mounting {
            assembly: 0,
            no_order: None,
            ways: ways.iter().copied().map(checked).collect(),
            group_ways: Vec::new(),
            homes: vec![moved(6), moved(7)],
            steps: vec![
                step("Place `plate` (the base).", &[1], vec![]),
                step(
                    "Put `frame` on it.",
                    &[3],
                    vec![slide(&[3], shift(0.0, 0.0, 40.0))],
                ),
                step(
                    "Slide `wheel` in.",
                    &[4],
                    vec![slide(&[4], shift(0.0, -50.0, 0.0))],
                ),
                step(
                    "Put the bolt in.",
                    &[5],
                    vec![screwed(5, [30.0, 30.0, 0.0])],
                ),
                step(
                    "Put `lid` on.",
                    &[6],
                    vec![slide(&[6], shift(0.0, 0.0, 30.0))],
                ),
                step(
                    "Put its bolt in.",
                    &[7],
                    vec![screwed(7, [82.0, 32.0, 0.0])],
                ),
                step(
                    "Move the lid down.",
                    &[],
                    vec![Track {
                        nodes: vec![6, 7],
                        pivot: [0.0; 3],
                        keys: vec![
                            key(0.0, Pose::STILL),
                            key(0.5, Pose::STILL),
                            key(1.0, shift(0.0, 0.0, -8.0)),
                        ],
                    }],
                ),
            ],
            checked: vec!["the way in of every part".into()],
            not_checked: vec!["joints".into(), "loads".into()],
        }],
    }
}

fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9)
}

fn at(a: &Arrangement, node: u32, p: [f64; 3]) -> [f64; 3] {
    a.pose(node).map_or(p, |pose| pose.point(p))
}

fn everything(_: u32) -> bool {
    true
}

// ---------------------------------------------------------------------------
// Poses
// ---------------------------------------------------------------------------

#[test]
fn a_pose_turns_about_its_pivot_and_then_shifts() {
    let quarter = Pose::turned([0.0, 0.0, std::f64::consts::FRAC_PI_2]);
    let p = Pose::about([10.0, 0.0, 0.0], quarter.turn, [0.0, 0.0, 3.0]);
    assert!(close(p.point([10.0, 0.0, 0.0]), [10.0, 0.0, 3.0]));
    assert!(close(p.point([12.0, 0.0, 0.0]), [10.0, 2.0, 3.0]));
    assert!(close(p.direction([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]));
    assert!(close(
        p.inverse().point(p.point([3.0, 4.0, 5.0])),
        [3.0, 4.0, 5.0]
    ));
    let q = Pose::about([0.0, 5.0, 1.0], Pose::turned([0.3, -0.2, 0.9]).turn, UP);
    let x = [1.0, -2.0, 7.0];
    assert!(close(p.then(&q).point(x), q.point(p.point(x))));
    assert!(p.then(&p.inverse()).is_still() && !p.is_still());

    let half = Pose::STILL.toward(&quarter, 0.5).point([1.0, 0.0, 0.0]);
    let r = std::f64::consts::FRAC_1_SQRT_2;
    assert!(close(half, [r, r, 0.0]), "{half:?}");
    // The two ends are the ones that were asked for, to the last digit.
    assert_eq!(p.toward(&q, 0.0), p);
    assert_eq!(p.toward(&q, 1.0), q);
    assert_eq!(p.toward(&q, f64::NAN), p);

    let b = BBox {
        min: [0.0; 3],
        max: [4.0, 2.0, 1.0],
    };
    let b = quarter.boxed(&b);
    assert!(close(b.min, [-2.0, 0.0, 0.0]) && close(b.max, [0.0, 4.0, 1.0]));
}

/// Of a quarter turn and the three quarters that lead to the same place, the quarter.
#[test]
fn between_two_keys_it_turns_the_shorter_way() {
    let turned = |deg: f64| Pose::turned([0.0, 0.0, deg.to_radians()]);
    let a = turned(350.0).toward(&turned(10.0), 0.5);
    assert!(close(a.point([1.0, 0.0, 0.0]), [1.0, 0.0, 0.0]), "{a:?}");
}

// ---------------------------------------------------------------------------
// Steps
// ---------------------------------------------------------------------------

#[test]
fn a_step_shows_what_is_in_what_moves_and_hides_the_rest() {
    let (scene, all) = (machine(), proven());
    all.check().unwrap();
    let m = &all.assemblies[0];

    let first = pose_at(&scene, m, 0, 0.0);
    assert_eq!(
        (&first.hidden[..], &first.marked[..]),
        (&[3, 4, 5, 6, 7, 8][..], &[1][..])
    );
    assert!(!first.displaces());

    let wheel = pose_at(&scene, m, 2, 0.25);
    assert_eq!(
        (&wheel.hidden[..], &wheel.marked[..]),
        (&[5, 6, 7, 8][..], &[4][..])
    );
    assert_eq!(wheel.moved.len(), 1, "the frame stays where it went");
    assert_eq!(at(&wheel, 4, [0.0; 3]), [0.0, -37.5, 0.0]);

    // The lid goes in where it is mounted, 8 mm higher, and stays there until it travels.
    assert_eq!(at(&pose_at(&scene, m, 4, 0.5), 6, [0.0; 3])[2], 23.0);
    let next = pose_at(&scene, m, 5, 0.0);
    assert_eq!(at(&next, 6, [0.0; 3])[2], 8.0);
    assert_eq!(at(&next, 7, [82.0, 32.0, 0.0])[2], 18.0);
    assert_eq!(pose_at(&scene, m, 6, 0.5).moved.len(), 2);
    assert_eq!(at(&pose_at(&scene, m, 6, 0.75), 7, [0.0; 3])[2], 4.0);
}

#[test]
fn after_the_last_step_everything_is_in_its_place() {
    let (scene, all) = (machine(), proven());
    let m = &all.assemblies[0];
    let end = pose_at(&scene, m, 6, 1.0);
    assert_eq!(end.moved, []);
    assert!(end.hidden.is_empty(), "the table is there again");
    // Past the last step, and past its end.
    assert_eq!(pose_at(&scene, m, usize::MAX, 7.0), end);
    // No number at all is the beginning.
    let begin = pose_at(&scene, m, 1, 0.0);
    for u in [f64::NAN, -3.0, f64::NEG_INFINITY] {
        assert_eq!(pose_at(&scene, m, 1, u), begin);
    }
    assert_eq!(
        pose_at(&scene, &Mounting::default(), 0, 0.5),
        Arrangement::default()
    );
}

/// The lid's bolt goes into the table, which was turned on a joint for the mounting: it is there
/// from that step on, on the lid it is fixed to, and one sees that it is not what the step is about.
#[test]
fn what_a_step_is_fixed_to_is_there_and_not_marked() {
    let (scene, mut all) = (machine(), proven());
    let m = &mut all.assemblies[0];
    m.steps[5].references = vec![8];
    let node = 8;
    let pose = shift(0.0, 0.0, 8.0);
    m.homes.push(Moved { node, pose });
    m.steps[6].tracks[0].nodes.push(8);
    all.check().unwrap();
    assert!(all.fits(&scene));
    let m = &all.assemblies[0];
    let before = pose_at(&scene, m, 4, 1.0);
    assert!(before.hidden.contains(&8) && before.pose(8).is_none());
    for u in [0.0, 0.5, 1.0] {
        let now = pose_at(&scene, m, 5, u);
        assert_eq!((&now.hidden[..], &now.marked[..]), (&[][..], &[7][..]));
        assert_eq!(at(&now, 8, [0.0; 3]), [0.0, 0.0, 8.0]);
    }
    let down = pose_at(&scene, m, 6, 0.75);
    assert_eq!(at(&down, 8, [0.0; 3]), at(&down, 6, [0.0; 3]));
    assert_eq!(down.marked, [6, 7]);
    let from = m.beginnings();
    assert_eq!(from.pose(8), Some(&pose), "the camera makes room for it");

    // Read back it is the same, and one that nothing is fixed to does not take part.
    let sent = serde_json::to_string(&all).unwrap();
    let read: Mountings = serde_json::from_str(&sent).unwrap();
    assert_eq!(read.assemblies[0].steps[5].references, [8]);
    let sent = serde_json::to_string(&proven()).unwrap();
    assert!(!sent.contains("references"), "{sent}");

    let refused = |change: &dyn Fn(&mut Mounting)| {
        let mut all = all.clone();
        change(&mut all.assemblies[0]);
        all.check().unwrap_err().to_string()
    };
    let no_reference = "a reference of a step";
    for (what, change) in [
        (
            no_reference,
            (|m| m.steps[5].references = vec![9]) as fn(&mut Mounting),
        ),
        (no_reference, |m| m.steps[4].references = vec![8]),
        // The lid is mounted.
        (no_reference, |m| m.steps[5].references = vec![8, 6]),
        ("where a body is mounted", |m| m.steps[5].references.clear()),
        ("moves before it comes", |m| {
            m.steps[4].tracks[0].nodes.push(8);
        }),
        ("goes on from", |m| {
            m.steps[5].tracks.push(slide(&[8], shift(0.0, 0.0, 1.0)));
            m.steps[6].tracks[0].keys[0].pose = shift(0.0, 0.0, 0.01);
        }),
        ("after the last step", |m| {
            m.steps[6].tracks[0].nodes.pop();
        }),
    ] {
        let why = refused(&change);
        assert!(why.contains(what), "{what}: {why}");
    }
    // What stands there is known to the scene as such.
    let mut other = scene.clone();
    other.assemblies[0].references.clear();
    assert!(!all.fits(&other));
}

/// Whatever another assembly shows would stand in the way of this one.
#[test]
fn the_steps_of_one_assembly_hide_the_others() {
    let mut scene = machine();
    let beside = Some([[200.0; 3], [210.0; 3]]);
    scene
        .nodes
        .push(node(None, NodeRole::Part, "beside", beside));
    let m = &proven().assemblies[0];
    assert!(pose_at(&scene, m, 2, 0.5).hidden.contains(&9));
    assert_eq!(pose_at(&scene, m, 6, 1.0).hidden, [9]);
}

/// Halfway between two keys, and never by a shorter way than all five turns.
/// Each body as it is at the beginning of the step it comes with: what a camera has to hold.
#[test]
fn the_beginnings_are_where_the_bodies_come_from() {
    let (scene, all) = (machine(), proven());
    let m = &all.assemblies[0];
    let from = m.beginnings();
    assert!(from.hidden.is_empty() && from.marked.is_empty());
    from.check(scene.nodes.len()).unwrap();
    for (i, s) in m.steps.iter().enumerate() {
        let begins = pose_at(&scene, m, i, 0.0);
        for body in &s.brings {
            assert_eq!(from.pose(*body), begins.pose(*body), "{body}");
        }
    }
}

#[test]
fn a_screw_turns_all_its_turns_and_advances_by_its_pitch() {
    let screw = screwed(5, [30.0, 30.0, 0.0]);
    let on_rim = [32.0, 30.0, 0.0];
    let mut turned = 0.0;
    let mut before = screw.at(0.0).point(on_rim);
    for i in 1..=2000 {
        let now = screw.at(f64::from(i) / 2000.0).point(on_rim);
        let angle = |p: [f64; 3]| (p[1] - 30.0).atan2(p[0] - 30.0);
        let step = (angle(now) - angle(before) + 3.0 * std::f64::consts::PI)
            .rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        turned += step;
        assert!(step > 0.0, "{i}");
        let sunk = before[2] - now[2];
        assert!(
            (sunk - step / std::f64::consts::TAU * 2.0).abs() < 1e-9,
            "{i}: {sunk} {step}"
        );
        assert!(((now[0] - 30.0).hypot(now[1] - 30.0) - 2.0).abs() < 1e-9);
        before = now;
    }
    assert!(
        (turned / std::f64::consts::TAU - 5.0).abs() < 1e-9,
        "{turned}"
    );
}

// ---------------------------------------------------------------------------
// Explosion
// ---------------------------------------------------------------------------

/// The boxes of the bodies, where they stand.
fn boxes(scene: &Scene, a: &Arrangement, nodes: &[u32]) -> Vec<(u32, BBox)> {
    let place = |n: &u32| {
        let b = scene.nodes[*n as usize].bbox.unwrap();
        (*n, a.pose(*n).map_or(b, |p| p.boxed(&b)))
    };
    nodes.iter().map(place).collect()
}

/// Two boxes that share more than a face.
fn overlap(all: &[(u32, BBox)]) -> Vec<(u32, u32)> {
    let mut out = Vec::new();
    for (i, (a, p)) in all.iter().enumerate() {
        for (b, q) in &all[i + 1..] {
            if (0..3).all(|k| p.min[k] < q.max[k] - 2e-3 && q.min[k] < p.max[k] - 2e-3) {
                out.push((*a, *b));
            }
        }
    }
    out
}

const BODIES: [u32; 6] = [1, 3, 4, 5, 6, 7];

#[test]
fn an_explosion_is_nothing_at_first_and_all_apart_at_the_end() {
    let scene = machine();
    let proven = proven();
    for by in [Units::Parts, Units::Groups] {
        for known in [None, Some(&proven)] {
            let e = Explosion::new(&scene, known, by, 1.0, &everything);
            assert_eq!(e.at(0.0), Arrangement::default(), "{by:?}");
            let apart = e.at(1.0);
            assert_eq!(overlap(&boxes(&scene, &apart, &BODIES)), [], "{by:?}");
            assert_eq!(apart.pose(1), None, "the base stays");
            assert_eq!(apart.pose(8), None, "and so does the table");
            assert_eq!(apart, e.at(1.0));
            assert_eq!(apart, e.at(9.0));
            assert_eq!(e.at(f64::NAN), Arrangement::default());
            let explode = Explode { amount: 1.0, by };
            let again = datum_view_proto::explode(&scene, known, explode, 1.0, &everything);
            assert_eq!(apart, again, "the same every time");
            // Nothing jumps on the way.
            let mut before = e.at(0.0);
            for i in 1..=200 {
                let now = e.at(f64::from(i) / 200.0);
                for n in BODIES {
                    let [a, b] = [&before, &now].map(|a| at(a, n, [0.0; 3]));
                    let step = (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f64::max);
                    assert!(step < 6.0, "{by:?} {n} {i}: {step}");
                }
                before = now;
            }
        }
    }
}

#[test]
fn every_part_leaves_along_its_way_from_where_the_one_below_has_gone() {
    let scene = machine();
    let e = Explosion::new(&scene, None, Units::Parts, 1.0, &everything);
    assert_eq!(e.standing, Standing::NotChecked);
    let gone = |n| at(&e.at(1.0), n, [0.0; 3]);
    let (frame, wheel, bolt, lid) = (gone(3), gone(4), gone(5), gone(6));
    assert_eq!([frame[0], frame[1]], [0.0, 0.0]);
    assert!(frame[2] > 0.0);
    assert_eq!(
        [wheel[0], wheel[2]],
        [0.0, frame[2]],
        "with the frame, then to the front"
    );
    assert!(wheel[1] < -30.0, "{wheel:?}");
    assert_eq!([bolt[0], bolt[1]], [0.0, wheel[1]]);
    assert!(bolt[2] > wheel[2] && lid[2] > frame[2]);
    // Halfway it is half as far.
    let half = at(&e.at(0.5), 4, [0.0; 3]);
    assert!(close(half.map(|v| 2.0 * v), wheel), "{half:?}");
    let [from, corner, seat] = e.trail(4).unwrap();
    assert!(close(from, wheel) && close(corner, frame) && close(seat, frame));
    assert_eq!(e.trail(1), None);
    // Wider gaps on demand.
    let wide = Explosion::new(&scene, None, Units::Parts, 2.0, &everything).at(1.0);
    assert!(at(&wide, 3, [0.0; 3])[2] > frame[2] + 1.0);
}

/// As a sheet draws the groups: apart, their bodies together, one line back for each.
#[test]
fn a_group_that_stays_closed_has_one_way_back() {
    let scene = machine();
    let e = Explosion::new(&scene, None, Units::Groups, 1.0, &everything);
    let closed = e.at(GROUPS_APART);
    let frame = at(&closed, 3, [0.0; 3]);
    assert!(frame[2] > 0.0);
    for inside in [4, 5] {
        assert_eq!(at(&closed, inside, [0.0; 3]), frame);
        assert_eq!(e.trail_of_group(inside), None);
    }
    let [from, corner, seat] = e.trail_of_group(3).unwrap();
    assert!(close(from, frame) && close(corner, [0.0; 3]) && close(seat, [0.0; 3]));
    // Open it goes further, and the wheel has left it.
    assert!(e.trail(3).unwrap()[0][2] >= from[2] && e.trail(4).is_some());
}

/// A closed tub. The lid went on with a gland in it, that with a ring on it, and with the gland's
/// nut below; the bolt came after them.
///
/// ```text
/// 0 machine    1 tub    2 lid    3 gland    4 ring    5 nut    6 bolt
/// ```
fn closed_tub() -> (Scene, Mountings) {
    let part = |name, bbox| node(Some(0), NodeRole::Part, name, Some(bbox));
    let nodes = vec![
        node(None, NodeRole::Group, "machine", None),
        part("tub", [[0.0, 0.0, 0.0], [60.0, 40.0, 30.0]]),
        part("lid", [[0.0, 0.0, 30.0], [60.0, 40.0, 33.0]]),
        part("gland", [[21.0, 11.0, 21.0], [39.0, 29.0, 37.0]]),
        part("ring", [[21.0, 11.0, 33.0], [39.0, 29.0, 34.0]]),
        part("nut", [[20.0, 10.0, 26.0], [40.0, 30.0, 30.0]]),
        part("bolt", [[3.0, 3.0, 23.0], [8.0, 8.0, 36.0]]),
    ];
    let down = [0.0, 0.0, -1.0];
    let on = |bench, w: Way| Way {
        bench: Some(bench),
        ..w
    };
    let ways = vec![
        way(1, None, None),
        way(2, 1, UP),
        on(2, way(3, 2, UP)),
        on(3, way(4, 3, down)),
        on(2, way(5, 3, down)),
        way(6, 2, UP),
    ];
    let bare = ways.iter().map(|w| Way { bench: None, ..*w });
    let scene = Scene {
        nodes,
        assemblies: vec![Assembly {
            node: 0,
            ways: bare.collect(),
            ..Assembly::default()
        }],
        ..Scene::default()
    };
    let known = Mountings {
        nodes: 7,
        assemblies: vec![Mounting {
            ways: (ways.into_iter())
                .map(|w| Way { checked: true, ..w })
                .collect(),
            steps: vec![step("Do it.", &[1, 2, 3, 4, 5, 6], vec![])],
            ..Mounting::default()
        }],
    };
    known.check().unwrap();
    (scene, known)
}

/// How far each of `nodes` is up when all is apart, and that nothing is in anything or jumps.
fn heights(e: &Explosion, scene: &Scene, nodes: &[u32]) -> Vec<f64> {
    let apart = e.at(1.0);
    assert_eq!(overlap(&boxes(scene, &apart, nodes)), []);
    assert_eq!(e.at(0.0), Arrangement::default());
    let mut before = e.at(0.0);
    for i in 1..=400 {
        let now = e.at(f64::from(i) / 400.0);
        for n in nodes {
            let [a, b] = [&before, &now].map(|a| at(a, *n, [0.0; 3])[2]);
            assert!((a - b).abs() < 2.0, "{n} jumps from {a} to {b} at {i}");
        }
        before = now;
    }
    nodes.iter().map(|n| at(&apart, *n, [0.0; 3])[2]).collect()
}

/// A group from the bench comes apart around the body it began with, also one that is on another
/// one, and goes as one from the machine then.
#[test]
fn what_was_put_together_on_the_bench_comes_apart_there() {
    let (scene, known) = closed_tub();
    let all = [1, 2, 3, 4, 5, 6];
    let new =
        |known, by, shown: &[u32]| Explosion::new(&scene, known, by, 1.0, &|n| shown.contains(&n));
    let e = new(Some(&known), Units::Parts, &all);
    assert_eq!(e.standing, Standing::Proven);
    let up = heights(&e, &scene, &all);
    let [tub, lid, gland, ring, nut, bolt] = up[..] else {
        panic!("{up:?}")
    };
    let gap = 0.05 * f64::sqrt(60.0 * 60.0 + 40.0 * 40.0 + 37.0 * 37.0);
    let near = |a: f64, b: f64| assert!((a - b).abs() < 0.01, "{a} is not {b}: {up:?}");
    assert_eq!(tub, 0.0);
    // The nut is right below the lid, and all of the group above the tub.
    near(30.0 + lid - (30.0 + nut), gap);
    near(26.0 + nut, 30.0 + gap);
    // The ring has left the gland downwards before that left the lid.
    near(21.0 + gland - (34.0 + ring), gap);
    near(33.0 + ring - (33.0 + lid), gap);
    assert!(23.0 + bolt > 33.0 + lid && bolt > lid);
    // Each line leads to the seat, where the part it goes onto has gone.
    let ends = |n| e.trail(n).unwrap().map(|p| p[2]);
    assert_eq!(ends(2), [lid, 0.0, 0.0]);
    assert_eq!(ends(5), [nut, gland, gland]);
    // Without the tub it is just as far apart but for the gap, which all of them together make.
    let alone = new(Some(&known), Units::Parts, &all[1..]);
    let alone = heights(&alone, &scene, &all[1..]);
    assert_eq!(alone[0], 0.0);
    assert!(alone[3] < 0.0 && alone[2] > 0.0, "{alone:?}");
    // Its first body is hidden: the next one is what the others leave.
    let headless = new(Some(&known), Units::Parts, &[1, 3, 4, 5]);
    heights(&headless, &scene, &[1, 3, 4, 5]);

    // Along the connectors alone nobody knows of the bench: the nut goes through the floor.
    let bare = heights(&new(None, Units::Parts, &all), &scene, &all);
    assert!(bare[4] < -30.0, "{bare:?}");
}

/// The groups of the source may be one that went in as one, only a part of it, or go across it.
#[test]
fn groups_of_the_source_and_of_the_bench_go_together() {
    for bodies in [
        vec![2, 3, 4, 5],
        vec![3, 4],
        vec![3, 5],
        vec![4, 5],
        vec![4, 6],
        vec![1, 5],
        vec![1, 2, 6],
    ] {
        let (mut scene, known) = closed_tub();
        scene.assemblies[0].groups = vec![Group {
            node: 0,
            bodies: bodies.clone(),
        }];
        let all = [1, 2, 3, 4, 5, 6];
        let e = Explosion::new(&scene, Some(&known), Units::Groups, 1.0, &everything);
        heights(&e, &scene, &all);
        let closed = e.at(GROUPS_APART);
        let gone = |n: &u32| at(&closed, *n, [0.0; 3]);
        assert!(bodies.iter().all(|n| gone(n) == gone(&bodies[0])));
        // The boxes in a closed group are in each other; no others are.
        let inside = |(a, b): &(u32, u32)| bodies.contains(a) && bodies.contains(b);
        let mut hit = overlap(&boxes(&scene, &closed, &all));
        hit.retain(|pair| !inside(pair));
        assert_eq!(hit, [], "{bodies:?}");
        if bodies == [3, 4] {
            assert!(gone(&5)[2] > 0.0 && gone(&5)[2] < gone(&2)[2]);
        }
    }
}

#[test]
fn on_the_bench_there_is_only_what_is_put_together_there() {
    let (_, good) = closed_tub();
    let refused = |change: &dyn Fn(&mut Vec<Way>)| {
        let mut all = good.clone();
        change(&mut all.assemblies[0].ways);
        let why = all.check().map_err(|e| e.to_string());
        why.is_err_and(|e| e.contains("put together with"))
    };
    // With one that comes later, with none, and with itself.
    assert!(refused(&|w| w[2].bench = Some(6)));
    assert!(refused(&|w| w[2].bench = Some(9)));
    assert!(refused(&|w| w[2].bench = Some(3)));
    // The base is not on the bench.
    assert!(refused(&|w| w[0].bench = Some(1)));
    // It goes onto something that is not in its group.
    assert!(refused(&|w| w[4].onto = Some(1)));
    assert!(refused(&|w| w[3].onto = Some(2)));
    // What it goes onto was not put together with that either.
    assert!(refused(&|w| (w[2].onto, w[2].bench) = (Some(2), Some(1))));
}

#[test]
fn a_way_with_a_corner_is_gone_around_the_corner() {
    let mut scene = machine();
    scene.assemblies[0].ways[2] = Way {
        first: [0.0, 0.0, 25.0],
        ..scene.assemblies[0].ways[2]
    };
    let e = Explosion::new(&scene, None, Units::Parts, 1.0, &everything);
    let [from, corner, seat] = e.trail(4).unwrap();
    assert!((corner[2] - seat[2] - 25.0).abs() < 1e-9 && corner[1] == seat[1]);
    assert!(from[1] < corner[1] && from[2] == corner[2]);
    // First only up.
    let early = at(&e.at(0.01), 4, [0.0; 3]);
    assert!(early[1] == 0.0 && early[2] > 0.0, "{early:?}");
}

/// Everything is as if the hidden part were not there, and opens around the first that is.
#[test]
fn hidden_parts_do_not_count() {
    let scene = machine();
    let of = |shown: &[u32]| {
        let e = Explosion::new(&scene, None, Units::Parts, 1.0, &|n| shown.contains(&n));
        e.at(1.0)
    };
    let only_head = of(&[3, 4, 5]);
    assert_eq!(only_head.pose(3), None, "the first of them stays");
    assert_eq!(
        only_head.moved.iter().map(|m| m.node).collect::<Vec<_>>(),
        [4, 5]
    );
    assert_eq!(overlap(&boxes(&scene, &only_head, &[3, 4, 5])), []);
    // Without the frame between them the lid is nearer.
    let (all, without) = (of(&BODIES), of(&[1, 6]));
    assert!(at(&without, 6, [0.0; 3])[2] < at(&all, 6, [0.0; 3])[2]);
    assert_eq!(of(&[6]), Arrangement::default());
}

#[test]
fn groups_move_first_and_open_then() {
    let mut scene = machine();
    scene.assemblies[0].ways[2].out = Some(UP);
    let e = Explosion::new(&scene, None, Units::Groups, 1.0, &everything);
    let closed = e.at(0.5);
    let gone = |a: &Arrangement, n| at(a, n, [0.0; 3]);
    let head = gone(&closed, 3);
    assert!(head[2] > 0.0);
    assert_eq!(
        [gone(&closed, 4), gone(&closed, 5)],
        [head; 2],
        "still one thing"
    );
    // The bolt between two groups, or none, is on its own.
    assert_ne!(gone(&closed, 7), gone(&closed, 6));
    let open = e.at(1.0);
    assert!(gone(&open, 4)[2] > gone(&open, 3)[2]);
    // Open it is higher, so the lid had to go on.
    assert!(gone(&open, 6)[2] > gone(&closed, 6)[2]);
}

/// Two assemblies beside each other and a loose part between them: what opens where it stands gets
/// out of the way of what stands there, and of what the other one opens.
#[test]
fn groups_that_stay_open_clear_of_each_other() {
    let part = |parent, bbox| node(Some(parent), NodeRole::Part, "part", Some(bbox));
    let group = |parent| node(parent, NodeRole::Group, "group", None);
    let mut scene = Scene::default();
    for x in [0.0, 50.0] {
        let top = scene.nodes.len() as u32;
        scene.nodes.extend([
            group(None),
            group(Some(top)),
            part(top + 1, [[x, 0.0, 0.0], [x + 20.0, 20.0, 5.0]]),
            // In a hole of the other one.
            part(top + 1, [[x + 2.0, 2.0, 0.0], [x + 18.0, 18.0, 5.0]]),
        ]);
        // Towards each other.
        let out = [if x == 0.0 { 1.0 } else { -1.0 }, 0.0, 0.0];
        scene.assemblies.push(Assembly {
            node: top,
            ways: vec![way(top + 2, None, None), way(top + 3, top + 2, out)],
            groups: vec![Group {
                node: top + 1,
                bodies: vec![top + 2, top + 3],
            }],
            references: vec![],
        });
    }
    let loose = scene.nodes.len() as u32;
    let bbox = BBox {
        min: [25.0, 0.0, 0.0],
        max: [30.0, 20.0, 10.0],
    };
    scene.nodes.push(Node {
        bbox: Some(bbox),
        ..node(None, NodeRole::Part, "loose", None)
    });
    let bodies: Vec<u32> = scene.bodies().collect();
    assert_eq!(bodies.len(), 5);
    for by in [Units::Parts, Units::Groups] {
        let apart = explode(&scene, None, Explode { amount: 1.0, by }, 1.0, &everything);
        assert_eq!(apart.moved.len(), 2, "the bases and the loose part stay");
        assert!(apart.pose(loose).is_none());
        assert_eq!(overlap(&boxes(&scene, &apart, &bodies)), [], "{by:?}");
    }
}

#[test]
fn a_note_says_what_nobody_has_checked() {
    let scene = machine();
    let mut all = proven();
    let standing =
        |known: &Mountings, by| Explosion::new(&scene, Some(known), by, 1.0, &everything).standing;
    assert_eq!(standing(&all, Units::Parts), Standing::Proven);
    // The head goes in piece by piece.
    assert_eq!(standing(&all, Units::Groups), Standing::NotProven);
    all.assemblies[0].group_ways = vec![Way {
        checked: true,
        ..way(2, 1, UP)
    }];
    all.check().unwrap();
    assert_eq!(standing(&all, Units::Groups), Standing::Proven);
    // Which way one without a direction goes is found here, also within its group.
    let mut vague = all.clone();
    let way = &mut vague.assemblies[0].ways[2];
    (way.onto, way.out) = (None, None);
    vague.check().unwrap();
    for by in [Units::Parts, Units::Groups] {
        assert_eq!(standing(&vague, by), Standing::NotProven, "{by:?}");
    }
    // Without an order it comes apart all the same, along the connectors.
    let none = Mountings {
        nodes: 9,
        assemblies: vec![Mounting {
            no_order: Some(NoOrder {
                why: "parts #1 are blocked".into(),
                stuck: vec![4],
            }),
            ..Mounting::default()
        }],
    };
    none.check().unwrap();
    let by = Units::Parts;
    let e = Explosion::new(&scene, Some(&none), by, 1.0, &everything);
    assert_eq!(e.standing, Standing::NotProven);
    let connectors = Explosion::new(&scene, None, by, 1.0, &everything);
    assert_eq!(e.at(0.7), connectors.at(0.7));
}

/// It is pulled apart from the pose it is mounted in, and gets there on the way.
#[test]
fn an_explosion_starts_from_the_pose_of_the_mounting() {
    let scene = machine();
    let all = proven();
    let e = Explosion::new(&scene, Some(&all), Units::Parts, 1.0, &everything);
    let lid = |a: f64| at(&e.at(a), 6, [0.0; 3])[2];
    let [gone, _, seat] = e.trail(6).unwrap();
    assert_eq!(lid(0.0), 0.0);
    // From 8 mm higher it goes as far as its trail says.
    assert!(gone[2] > seat[2]);
    assert!((lid(1.0) - 8.0 - gone[2]).abs() < 1e-9, "{}", lid(1.0));
}

#[test]
fn a_part_without_a_connector_moves_away_from_the_others() {
    let mut scene = machine();
    scene.assemblies[0].ways[4] = way(6, None, None);
    let apart = Explosion::new(&scene, None, Units::Parts, 1.0, &everything).at(1.0);
    assert_eq!(overlap(&boxes(&scene, &apart, &BODIES)), []);
    assert!(at(&apart, 6, [0.0; 3])[2] > 0.0, "it is above them");
}

#[test]
fn a_box_is_clear_of_all_in_its_way_and_no_farther() {
    let b = |min, max| BBox { min, max };
    let plate = b([0.0; 3], [10.0, 10.0, 2.0]);
    let pin = [b([4.0, 4.0, -5.0], [6.0, 6.0, 1.0])];
    let clear = |out, taken: &[BBox]| clear_along(&pin, out, taken, 3.0);
    assert!((clear(UP, &[plate]) - 10.0).abs() < 0.01);
    assert!((clear([0.0, 0.0, -1.0], &[plate]) - 4.0).abs() < 0.01);
    assert!((clear([1.0, 0.0, 0.0], &[plate]) - 9.0).abs() < 0.01);
    // It would fit between, but not with the gap.
    let above = b([0.0, 0.0, 13.0], [10.0, 10.0, 20.0]);
    assert!((clear(UP, &[plate, above]) - 28.0).abs() < 0.01);
    // What stands beside the way is not in it.
    let beside = b([6.0, 0.0, 0.0], [10.0, 10.0, 90.0]);
    assert_eq!(clear(UP, &[beside]), 3.0);
    let endless = b([0.0; 3], [f64::INFINITY; 3]);
    assert!(clear([0.6, 0.0, 0.8], &[plate, endless]).is_finite());
}

#[test]
fn one_arrangement_glides_into_another() {
    let scene = machine();
    let [a, b] = [Units::Parts, Units::Groups]
        .map(|by| Explosion::new(&scene, None, by, 1.0, &everything).at(1.0));
    assert_eq!(a.toward(&b, 1.0), b);
    assert_eq!(a.toward(&b, 0.0), a);
    let half = a.toward(&b, 0.5);
    for n in BODIES {
        let [p, q, h] = [&a, &b, &half].map(|x| at(x, n, [0.0; 3]));
        assert!(close(h, std::array::from_fn(|k| 0.5 * (p[k] + q[k]))));
    }
    // From nothing, and back.
    let back = a.toward(&Arrangement::default(), 0.5);
    assert!(close(
        at(&back, 3, [0.0; 3]).map(|v| 2.0 * v),
        at(&a, 3, [0.0; 3])
    ));
}

/// The same machine, each body from a line of its own in the source.
fn drawn() -> Scene {
    let mut scene = machine();
    for (node, line) in scene.nodes.iter_mut().zip(1u32..) {
        node.source = Some(SourceRef {
            file: "machine.datum".into(),
            line,
            ..SourceRef::default()
        });
    }
    scene
}

// Value: protects=the parts stay where one sees them while a value is tried, and what is shown then
// is never called checked; fails_when=the last known ways are thrown away with the build they were
// found for, or keep their proof; why_new=seen in a review; no_claim=when the viewer uses them
// (datum-view app/tests/mounting.rs)
#[test]
fn the_ways_of_a_build_hold_for_the_next_one_as_a_picture() {
    let before = drawn();
    let mut known = proven();
    // Not as its connector says.
    known.assemblies[0].ways[2].out = Some([1.0, 0.0, 0.0]);
    let apart = |scene: &Scene, known: Option<&Mountings>| {
        Explosion::new(scene, known, Units::Parts, 1.0, &everything)
    };
    let mut after = drawn();
    let lid = after.nodes[6].bbox.as_mut().unwrap();
    lid.max[2] += 1.0;
    let carried = known.carried(&before, &after).unwrap();
    let ways = &carried.assemblies[0].ways;
    let bare = |w: &Way| Way {
        checked: false,
        ..*w
    };
    let was: Vec<Way> = known.assemblies[0].ways.iter().map(bare).collect();
    assert_eq!((ways, carried.assemblies[0].steps.len()), (&was, 0));
    assert_eq!(carried.assemblies[0].homes, known.assemblies[0].homes);
    let (old, new) = (apart(&before, Some(&known)), apart(&after, Some(&carried)));
    assert_eq!(
        (old.standing, new.standing),
        (Standing::Proven, Standing::NotProven)
    );
    for node in [3, 4, 5, 6, 7] {
        let [a, b] = [&old, &new].map(|e| e.at(1.0).pose(node).unwrap().shift);
        let far = (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f64::max);
        assert!(far < 2.0, "{node}: {a:?} {b:?}");
    }
    // And on to the one after that.
    assert_eq!(carried.carried(&after, &before), Some(carried));
    // Without an order there is nothing to take over.
    known.assemblies[0].no_order = Some(NoOrder::default());
    assert_eq!(known.carried(&before, &after), None);
}

// Value: protects=no part goes the way of another one: only what the source makes at the same place,
// and holds in the same way, keeps its way, and the rest goes along its connector; fails_when=parts
// are told by their names or numbers; why_new=seen in a review; no_claim=what an edit does to the
// places of the source
#[test]
fn a_way_belongs_to_one_part_and_to_no_other() {
    let before = drawn();
    let known = proven();
    let kept = |after: &Scene| -> Vec<u32> {
        let carried = known.carried(&before, after);
        let ways = carried.map_or(vec![], |c| c.assemblies[0].ways.clone());
        ways.iter().map(|w| w.node).collect()
    };
    let all = [1, 3, 4, 5, 6, 7];
    assert_eq!(kept(&before), all);
    // In a loop the value of its variable may be the one that is tried, but not the pass.
    let looped = |pass, value: &str| {
        let mut scene = drawn();
        scene.nodes[7].chain = vec![ChainStep::Loop {
            var: "x".into(),
            pass,
            value: Some(value.into()),
            at: SourceRef::default(),
        }];
        scene
    };
    let same = |pass, value| {
        let ways = known.carried(&looped(0, "4mm"), &looped(pass, value));
        ways.unwrap().assemblies[0].ways.len()
    };
    assert_eq!((same(0, "5mm"), same(1, "4mm")), (6, 5));

    // The wheel is gone, and the bolt that went onto it has its number and its name.
    let mut fewer = drawn();
    fewer.nodes.remove(4);
    let ways = &mut fewer.assemblies[0].ways;
    *ways = vec![
        way(1, None, None),
        way(3, 1, UP),
        way(4, 3, [0.0, -1.0, 0.0]),
        way(5, 3, UP),
        way(6, 5, UP),
    ];
    fewer.nodes[4].name = "wheel".into();
    assert_eq!(kept(&fewer), [1, 3, 5, 6], "not what is 4 now");
    let carried = known.carried(&before, &fewer).unwrap();
    let all = Explosion::new(&fewer, Some(&carried), Units::Parts, 1.0, &everything);
    let bolt = all.at(1.0).pose(4).unwrap().shift;
    assert!(
        bolt[1] < 0.0 && bolt[0] == 0.0,
        "as its connector: {bolt:?}"
    );

    // The value has turned the frame over, and the wheel and the lid with it.
    let mut turned = drawn();
    turned.assemblies[0].ways[1].out = Some([0.0, 0.0, -1.0]);
    assert_eq!(kept(&turned), [1]);
    // One place of the source that makes one more now: nobody can say which is which.
    let twins = |count: usize| {
        let mut scene = drawn();
        for node in [5, 7].into_iter().take(count) {
            scene.nodes[node].source = None;
        }
        scene
    };
    let of_twins = known.carried(&twins(1), &twins(2)).unwrap();
    let nodes: Vec<u32> = of_twins.assemblies[0].ways.iter().map(|w| w.node).collect();
    assert_eq!(nodes, [1, 3, 4, 6]);
    // One line more in the source, below the base: what is made on the line of the lid is the bolt.
    let mut edited = drawn();
    for node in &mut edited.nodes[5..] {
        node.source.as_mut().unwrap().line += 1;
    }
    assert_eq!(known.carried(&before, &edited), None);
}

/// What a group is moved by moves everything in it.
#[test]
fn what_is_below_a_moved_node_goes_with_it() {
    let scene = machine();
    let pose = shift(1.0, 2.0, 3.0);
    let a = Arrangement {
        moved: vec![Moved { node: 2, pose }],
        ..Arrangement::default()
    };
    let all = a.by_node(&scene);
    assert_eq!([all[2], all[3], all[4]], [Some(pose); 3]);
    assert_eq!([all[0], all[1], all[5]], [None; 3]);
}

// ---------------------------------------------------------------------------
// The wire
// ---------------------------------------------------------------------------

/// As it is, whatever is wrong with it: [`encode_scene`] refuses what does not fit together.
fn sent(scene: &Scene) -> Vec<u8> {
    scene_file(scene, &Default::default()).unwrap()
}

#[test]
fn a_mounting_and_what_a_view_showed_survive_the_wire() {
    let scene = machine();
    assert_eq!(decode_scene(&sent(&scene)).unwrap(), scene);

    let mut third = proven();
    third.assemblies[0].steps[1].tracks[0].keys[0].pose = shift(1.0 / 3.0, 0.1 + 0.2, 1e-7);
    // What rounding left of a whole number: the last digit of that may change on the way.
    for step in &mut third.assemblies[0].steps {
        for key in step.tracks.iter_mut().flat_map(|t| &mut t.keys) {
            let whole = |v: &f64| (v - v.round()).abs() < 1e-12;
            let turn = key.pose.turn.iter_mut().filter(|v| whole(v));
            turn.for_each(|v| *v = v.round());
        }
    }
    for result in [
        Ok(Answer::Mounting(third.clone())),
        Err(QueryError::SourceChanged),
        Err(QueryError::TimeLimit { seconds: 300.0 }),
        Err(QueryError::OnePart),
    ] {
        let m = ServerMsg::Answer { request: 4, result };
        let text = serde_json::to_string(&m).unwrap();
        assert_eq!(
            serde_json::from_str::<ServerMsg>(&text).unwrap(),
            m,
            "{text}"
        );
    }
    let ask = ClientMsg::Query {
        request: 4,
        generation: 3,
        query: Query::Mounting,
    };
    let text = serde_json::to_string(&ask).unwrap();
    assert_eq!(serde_json::from_str::<ClientMsg>(&text).unwrap(), ask);

    let explode = Explode {
        amount: 1.0 / 3.0,
        by: Units::Groups,
    };
    let seen = [
        Apart {
            why: ApartWhy::Explode {
                explode,
                standing: Standing::NotProven,
            },
            arrangement: Explosion::new(&scene, None, Units::Groups, 1.0, &everything).at(0.4),
        },
        Apart {
            why: ApartWhy::Step {
                assembly: 0,
                step: 5,
                of: 7,
                done: 0.3,
                text: "Put its bolt in.".into(),
            },
            arrangement: pose_at(&scene, &third.assemblies[0], 5, 0.3),
        },
    ];
    for apart in seen {
        apart.check(scene.nodes.len()).unwrap();
        let v = ViewState {
            apart: Some(Box::new(apart)),
            ..ViewState::default()
        };
        let text = serde_json::to_string(&v).unwrap();
        assert_eq!(
            serde_json::from_str::<ViewState>(&text).unwrap(),
            v,
            "{text}"
        );
    }
    for apart in [
        ApartSpec::Explode(explode),
        ApartSpec::Step {
            assembly: 0,
            step: 2,
        },
    ] {
        let l = Layout {
            apart: Some(apart),
            ..Layout::default()
        };
        let text = serde_json::to_string(&l).unwrap();
        assert_eq!(serde_json::from_str::<Layout>(&text).unwrap(), l, "{text}");
    }
    // A view of everything in its place says nothing about it.
    let text = serde_json::to_string(&ViewState::default()).unwrap();
    assert!(!text.contains("apart"), "{text}");
}

/// A body that the answer has forgotten would be hidden in every step and after the last one.
#[test]
fn a_mounting_fits_only_the_scene_it_brings_in_whole() {
    let scene = machine();
    let whole = proven();
    assert!(whole.fits(&scene));
    let mut short = proven();
    let m = &mut short.assemblies[0];
    m.ways.pop();
    m.homes.pop();
    m.steps.iter_mut().for_each(|s| {
        s.brings.retain(|n| *n != 7);
        s.tracks
            .iter_mut()
            .for_each(|t| t.nodes.retain(|n| *n != 7));
    });
    short.check().unwrap();
    assert!(!short.fits(&scene));
    // Without an order nothing is brought in, and that is an answer too.
    let none = Mountings {
        nodes: 9,
        assemblies: vec![Mounting {
            no_order: Some(NoOrder::default()),
            ..Mounting::default()
        }],
    };
    assert!(none.fits(&scene));
    let other = Mountings { nodes: 8, ..none };
    assert!(
        !other.fits(&scene)
            && !Mountings {
                nodes: 9,
                ..Default::default()
            }
            .fits(&scene)
    );
}

#[test]
fn a_scene_with_a_broken_assembly_is_refused() {
    type Break = fn(&mut Assembly);
    let broken: [(&str, Break); 13] = [
        ("assembly's node", |a| a.node = 9),
        ("number of an assembly's bodies", |a| {
            a.ways.clear();
            a.groups.clear();
        }),
        ("way of a body", |a| a.ways[1].node = 9),
        ("way of a body", |a| a.ways[1].out = Some([0.0, 0.0, 2.0])),
        ("way of a body", |a| a.ways[1].out = Some([0.0; 3])),
        ("way of a body", |a| a.ways[1].first[2] = 1e300),
        ("goes onto", |a| a.ways[1].onto = Some(6)),
        ("goes onto", |a| a.ways[1].onto = Some(3)),
        ("there twice", |a| a.ways[2].node = 3),
        ("group's bodies", |a| a.groups[0].node = 9),
        ("group's bodies", |a| a.groups[0].bodies.push(8)),
        ("two groups", |a| a.groups.push(a.groups[0].clone())),
        ("reference's node", |a| a.references.push(9)),
    ];
    for (what, break_it) in broken {
        let mut s = machine();
        break_it(&mut s.assemblies[0]);
        for refused in [decode_scene(&sent(&s)).err(), encode_scene(&s).err()] {
            match refused {
                Some(ProtoError::Decode(why)) => assert!(why.contains(what), "{what}: {why}"),
                other => panic!("{what}: {other:?}"),
            }
        }
    }
    // JSON has no such number, so it does not even get that far.
    let mut s = machine();
    s.assemblies[0].ways[1].out = Some([0.0, f64::NAN, 1.0]);
    assert!(decode_scene(&sent(&s)).is_err());
}

/// It comes from anywhere, and then every track begins where the last one ended: also when they
/// turn about different points.
#[test]
fn a_body_goes_on_from_where_it_was_left() {
    let quarter = Pose::turned([0.0, 0.0, std::f64::consts::FRAC_PI_2]);
    let turned = |z| Pose {
        shift: [0.0, 0.0, z],
        ..quarter
    };
    let begins = |beside: f64| {
        let mut all = proven();
        let steps = &mut all.assemblies[0].steps;
        let pivot = [30.0, 30.0, 0.0];
        steps[1].tracks[0].pivot = pivot;
        steps[1].tracks[0].keys = vec![key(0.0, turned(40.0)), key(1.0, turned(5.0))];
        let left = Pose::about(pivot, quarter.turn, [beside, 0.0, 5.0]);
        steps.insert(2, step("Turn it.", &[], vec![slide(&[3], left)]));
        all.check()
    };
    begins(0.0).unwrap();
    begins(0.9 * END_MM).unwrap();
    let why = begins(1.1 * END_MM).unwrap_err().to_string();
    assert!(why.contains("goes on from"), "{why}");
}

#[test]
fn a_broken_mounting_is_refused_when_it_is_read() {
    type Break = fn(&mut Mounting);
    let broken: [(&str, Break); 27] = [
        ("assembly's node", |m| m.assembly = 9),
        ("number of steps", |m| m.steps.clear()),
        ("number of steps", |m| {
            m.steps = vec![Step::default(); MAX_STEPS + 1];
        }),
        ("number of keys", |m| {
            m.steps[1].tracks[0].keys = vec![key(1.0, Pose::STILL); MAX_KEYS + 1];
        }),
        ("number of keys", |m| m.steps[1].tracks[0].keys.clear()),
        ("way of a group", |m| m.group_ways = vec![way(9, 1, UP)]),
        ("way of a group", |m| m.group_ways = vec![way(2, 8, UP)]),
        ("moved body", |m| m.homes.reverse()),
        ("moved body", |m| m.homes[0].pose.turn = [0.0; 4]),
        ("where a body is mounted", |m| m.homes[1].node = 8),
        ("a body of a step", |m| m.steps[0].brings = vec![8]),
        ("comes twice", |m| m.steps[1].brings = vec![3, 3]),
        ("comes twice", |m| m.steps[1].brings = vec![3, 1]),
        ("moves before it comes", |m| {
            m.steps[1].tracks[0].nodes.push(6);
        }),
        ("two ways at once", |m| {
            m.steps[1].tracks[0].nodes.push(3);
        }),
        ("never comes", |m| {
            m.steps[4] = Step::default();
            m.steps[6].tracks[0].nodes = vec![7];
        }),
        ("goes on from", |m| {
            m.steps[6].tracks[0].keys[0].pose = shift(0.0, 0.0, 0.01);
        }),
        // At one moment it is in one place.
        ("another's too", |m| {
            let keys = &mut m.steps[1].tracks[0].keys;
            let last = keys[keys.len() - 1];
            keys.insert(
                keys.len() - 1,
                Key {
                    pose: shift(0.0, 0.0, 1.0),
                    ..last
                },
            );
        }),
        // Put down without a motion it is in its place.
        ("goes on from", |m| {
            m.steps[4].tracks.clear();
            m.steps[6].tracks[0].keys[0].pose = shift(0.0, 0.0, 0.01);
        }),
        ("after the last step", |m| {
            m.steps.pop();
        }),
        ("after the last step", |m| {
            m.steps[1].tracks[0].keys[1].pose = shift(0.0, 0.0, 0.01);
        }),
        ("key's pose", |m| m.steps[1].tracks[0].pivot[0] = 1e300),
        ("key's pose", |m| {
            m.steps[1].tracks[0].keys[0].pose.turn = [0.0, 0.0, 0.0, 1.1];
        }),
        ("key's moment", |m| m.steps[1].tracks[0].keys.reverse()),
        ("key's moment", |m| m.steps[1].tracks[0].keys[1].at = 1.5),
        ("turn between two keys", |m| {
            m.steps[3].tracks[0].keys.remove(3);
        }),
        ("without a proven order", |m| {
            m.no_order = Some(NoOrder::default());
        }),
    ];
    for (what, break_it) in broken {
        let mut m = proven();
        break_it(&mut m.assemblies[0]);
        let text = serde_json::to_string(&Answer::Mounting(m)).unwrap();
        let why = serde_json::from_str::<Answer>(&text)
            .expect_err(what)
            .to_string();
        assert!(why.contains(what), "{what}: {why}");
    }
    let twice = Mountings {
        assemblies: [proven().assemblies, proven().assemblies].concat(),
        nodes: 9,
    };
    assert!(twice.check().is_err());
}

#[test]
fn a_view_with_broken_poses_is_refused() {
    let good = Apart {
        why: ApartWhy::Explode {
            explode: Explode::default(),
            standing: Standing::NotChecked,
        },
        arrangement: Arrangement {
            moved: vec![2, 5]
                .into_iter()
                .map(|node| Moved {
                    node,
                    pose: shift(0.0, 0.0, 1.0),
                })
                .collect(),
            hidden: vec![1, 3],
            marked: vec![4],
        },
    };
    good.check(9).unwrap();
    type Break = fn(&mut Apart);
    let broken: [Break; 9] = [
        |a| a.arrangement.moved[1].node = 9,
        |a| a.arrangement.moved[1].node = 2,
        |a| a.arrangement.moved.reverse(),
        |a| a.arrangement.moved[0].pose.shift[1] = f64::NAN,
        |a| a.arrangement.moved[0].pose.turn[3] = f64::NAN,
        |a| a.arrangement.moved[0].pose.turn = [0.0; 4],
        |a| a.arrangement.hidden = vec![3, 3],
        |a| a.arrangement.marked = vec![u32::MAX],
        |a| {
            a.why = ApartWhy::Explode {
                explode: Explode {
                    amount: 1.1,
                    by: Units::Parts,
                },
                standing: Standing::Proven,
            }
        },
    ];
    for (i, break_it) in broken.into_iter().enumerate() {
        let mut a = good.clone();
        break_it(&mut a);
        assert!(a.check(9).is_err(), "{i}: {a:?}");
    }
}
