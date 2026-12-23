//! Pulling the parts apart, and the steps of the mounting.

use std::f64::consts::FRAC_1_SQRT_2;

use egui::{Key, Theme};

use super::super::Action;
use super::demo::Build;
use super::early::{body, shown, status, wait};
use super::parameters::{frames, started, Finger};
use super::shots::shoot;
use super::*;
use datum_view_proto::Key as Moment;

const UP: [f64; 3] = [0.0, 0.0, 1.0];

/// A stand of a base and two legs, on it a head with its screw, and a table that is only drawn.
fn machine(generation: u64) -> Scene {
    use NodeRole::{Group as Together, Part};
    let mut b = Build::default();
    let rig = b.node(None, Together, "kopf_assembly", "assembly");
    let stand = b.node(Some(rig), Together, "stand", "assembly");
    let base = b.node(Some(stand), Part, "2100_base", "box");
    b.cuboid(base, [0.0, 10.0, -8.0], [120.0, 70.0, 0.0]);
    let mut legs = Vec::new();
    for x in [8.0, 98.0] {
        let leg = b.node(Some(stand), Part, "2102_leg", "extrude");
        b.cuboid(leg, [x, 30.0, 0.0], [x + 14.0, 50.0, 60.0]);
        legs.push(leg);
    }
    let head = b.node(Some(rig), Together, "head", "assembly");
    let kopf = b.node(Some(head), Part, "2101_kopf", "cut");
    b.cuboid(kopf, [0.0, 0.0, 60.0], [120.0, 80.0, 72.0]);
    let screw = b.node(Some(head), Part, "M6x20_ISO4762", "");
    b.round(screw, [15.0, 40.0], 5.0, [72.0, 78.0], false);
    let table = b.node(Some(rig), Part, "table", "box");
    b.cuboid(table, [-20.0, -10.0, -12.0], [140.0, 90.0, -8.0]);

    let way = |node, onto| Way {
        node,
        onto: Some(onto),
        out: Some(UP),
        ..Way::default()
    };
    let ground = Way {
        node: base,
        ..Way::default()
    };
    b.scene.assemblies = vec![Assembly {
        node: rig,
        ways: vec![
            ground,
            way(legs[0], base),
            way(legs[1], base),
            way(kopf, legs[0]),
            way(screw, kopf),
        ],
        groups: vec![
            Group {
                node: stand,
                bodies: vec![base, legs[0], legs[1]],
            },
            Group {
                node: head,
                bodies: vec![kopf, screw],
            },
        ],
        references: vec![table],
    }];
    b.scene.generation = generation;
    b.scene.title = "kopf_assembly.datum".into();
    b.scene
}

const STEPS: [&str; 4] = [
    "Place `2100_base`",
    "Lower both `2102_leg` onto `2100_base`, 90 mm down",
    "Lower `2101_kopf` onto `2102_leg`, 50 mm down",
    "Put in 1 x ISO 4762 M6x20 and tighten: from `2101_kopf` into `2102_leg`",
];

/// The order a server has proven for [`machine`].
fn order(s: &Scene) -> Mountings {
    let a = &s.assemblies[0];
    let [base, one, two, kopf, screw] = std::array::from_fn(|i| a.ways[i].node);
    let key = |at, turn, z| Moment {
        at,
        pose: Pose {
            turn,
            shift: [0.0, 0.0, z],
        },
    };
    let still = Pose::STILL.turn;
    let straight = |nodes: Vec<u32>, z| Track {
        nodes,
        pivot: [0.0; 3],
        keys: vec![key(0.0, still, z), key(1.0, still, 0.0)],
    };
    // Three turns in quarters.
    let turned = |i: i32| match i % 4 {
        0 => [0.0, 0.0, 0.0, 1.0],
        1 => [0.0, 0.0, FRAC_1_SQRT_2, FRAC_1_SQRT_2],
        2 => [0.0, 0.0, 1.0, 0.0],
        _ => [0.0, 0.0, FRAC_1_SQRT_2, -FRAC_1_SQRT_2],
    };
    let turns = (0..=12).map(|i| key(f64::from(i) / 12.0, turned(12 - i), f64::from(12 - i)));
    let screwed = Track {
        nodes: vec![screw],
        pivot: [15.0, 40.0, 0.0],
        keys: turns.collect(),
    };
    let step = |i: usize, brings: Vec<u32>, tracks| Step {
        text: STEPS[i].into(),
        brings,
        tracks,
        ..Step::default()
    };
    let checked = |w: &Way| Way {
        checked: true,
        // Not quite where the connector alone would have it.
        first: match w.node == kopf {
            true => [0.0, 5.0, 0.0],
            false => [0.0; 3],
        },
        ..*w
    };
    let mounting = Mounting {
        assembly: a.node,
        ways: a.ways.iter().map(checked).collect(),
        steps: vec![
            step(0, vec![base], vec![]),
            step(1, vec![one, two], vec![straight(vec![one, two], 90.0)]),
            step(2, vec![kopf], vec![straight(vec![kopf], 50.0)]),
            step(3, vec![screw], vec![screwed]),
        ],
        checked: vec!["the way in of every part".into()],
        not_checked: vec!["joints".into(), "loads".into(), "motion".into()],
        ..Mounting::default()
    };
    let all = Mountings {
        nodes: s.nodes.len() as u32,
        assemblies: vec![mounting],
    };
    all.check().unwrap();
    all
}

/// The two legs keep each other out.
fn no_order(s: &Scene) -> Mountings {
    let a = &s.assemblies[0];
    Mountings {
        nodes: s.nodes.len() as u32,
        assemblies: vec![Mounting {
            assembly: a.node,
            no_order: Some(NoOrder {
                why: "The way in of each of them is closed by the other one.".into(),
                stuck: vec![a.ways[1].node, a.ways[2].node],
            }),
            checked: vec!["the way in of every part".into()],
            ..Mounting::default()
        }],
    }
}

impl Rig {
    /// By its button, which is in a menu where there is no room for it.
    fn open(&mut self, tool: &str) {
        if self.h.query_by_label(tool).is_none() {
            self.click("Explode or mounting");
        }
        self.click(tool);
    }

    /// The list of all steps, if it is not there.
    fn list(&mut self) {
        let show = self.h.query_by_label_contains("Show the list of steps");
        if let Some(show) = show {
            show.click();
        }
        self.settle();
    }

    fn mounted() -> Rig {
        Rig::new(FakeServer::with(machine(12)))
    }

    /// The open question for the mounting order.
    fn asked(&self) -> (u64, u64) {
        match self.server.get().last_query() {
            Some((request, generation, Query::Mounting)) => (request, generation),
            other => panic!("the last question is {other:?}"),
        }
    }

    fn answer(&mut self, result: Result<Mountings, QueryError>) {
        let (request, _) = self.asked();
        let result = result.map(Answer::Mounting);
        let msg = ServerMsg::Answer { request, result };
        self.server.get().say(msg);
        self.settle();
    }

    fn found(&mut self) {
        let order = order(&self.scene());
        self.answer(Ok(order));
    }

    /// How everything stands in the 3D view.
    fn stands(&self) -> Arrangement {
        self.view.get().stands.last().cloned().unwrap_or_default()
    }

    /// Everything is where it belongs, and to be seen.
    #[track_caller]
    fn is_together(&self) {
        let stands = self.stands();
        assert!(stands.moved.is_empty(), "{:?}", stands.moved);
        assert!(stands.hidden.is_empty(), "{:?}", stands.hidden);
    }

    /// Press the slider there, from 0 to 1.
    fn slide(&mut self, amount: f32) {
        let r = self.h.get_by_label("How far apart").rect();
        // Its knob goes no farther than to the ends.
        let r = r.shrink2(egui::vec2(8.0, 0.0));
        let x = r.left() + amount * r.width();
        self.mouse_click(egui::pos2(x, r.center().y));
    }

    fn is_off(&self, label: &str) -> bool {
        self.h.get_by_label(label).accesskit_node().is_disabled()
    }

    /// The names of the hidden bodies.
    fn hidden(&self) -> Vec<String> {
        let scene = self.scene();
        let name = |n: &u32| scene.nodes[*n as usize].name.clone();
        self.stands().hidden.iter().map(name).collect()
    }

    fn marked(&self) -> Vec<String> {
        let scene = self.scene();
        let name = |n: &u32| scene.nodes[*n as usize].name.clone();
        self.stands().marked.iter().map(name).collect()
    }

    fn cancelled(&self) -> Vec<u64> {
        let server = self.server.get();
        let request = |m: &ClientMsg| match m {
            ClientMsg::Cancel { request } => Some(*request),
            _ => None,
        };
        server.heard.iter().filter_map(request).collect()
    }

    /// Frames until nothing plays any more; how many.
    fn play_out(&mut self) -> usize {
        for n in 0..200 {
            if !self.app().stage.player.runs() {
                return n;
            }
            self.h.step();
        }
        panic!("it never ends");
    }

    /// One step on, and pause while it moves.
    fn stop_in_the_middle(&mut self) {
        self.h.get_by_label("Step on").click();
        self.h.step();
        // Every event has a frame of its own here, a quarter of a second.
        self.key(Key::Space);
        assert!(!self.app().stage.player.runs());
    }

    /// In how many seconds the next frame is wanted.
    fn next_frame(&self) -> f64 {
        let delay = |v: &egui::ViewportOutput| v.repaint_delay.as_secs_f64();
        let all = self.h.output().viewport_output.values().map(delay);
        all.fold(f64::INFINITY, f64::min)
    }

    /// The Mounting card with its steps.
    fn with_steps() -> Rig {
        let mut rig = Rig::mounted();
        rig.click("Mounting");
        rig.found();
        rig
    }

    /// How far up the body is from its place.
    fn up(&self, name: &str) -> f64 {
        let node = self.node(name, 0);
        self.stands().pose(node).map_or(0.0, |p| p.shift[2])
    }
}

// ---------------------------------------------------------------------------
// Explode
// ---------------------------------------------------------------------------

/// The parts come apart along the connectors before anybody has checked anything, and glide to
/// where the checked ways lead.
#[test]
fn explode_works_at_once_and_then_shows_the_checked_ways() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    rig.must_say("Not checked yet. Working out the mounting order…");
    assert_eq!(rig.asked().1, 12);
    let kopf = rig.node("2101_kopf", 0);
    let by_connector = *rig.stands().pose(kopf).expect("it has moved");
    assert_eq!(by_connector.shift[1], 0.0);
    assert!(rig.up("M6x20_ISO4762") > rig.up("2101_kopf"));
    assert!(rig.up("2101_kopf") > rig.up("2102_leg"));
    assert!(rig.up("2102_leg") > 0.0);
    // What the machine stands on is in place, and there.
    let table = rig.node("table", 0);
    assert!(rig.stands().pose(table).is_none() && rig.stands().hidden.is_empty());
    let since = rig.app().stage.search.since().unwrap();
    while rig.app().now - since < 12.0 {
        rig.settle();
    }
    rig.must_say("Working out the mounting order… 12 s");

    let (request, _) = rig.asked();
    let result = Ok(Answer::Mounting(order(&rig.scene())));
    rig.server.get().say(ServerMsg::Answer { request, result });
    rig.h.step();
    rig.h.step();
    let half_way = rig.stands().pose(kopf).unwrap().shift[1];
    assert!(0.0 < half_way && half_way < 5.0, "it glides: {half_way}");
    rig.settle();
    assert_eq!(rig.stands().pose(kopf).unwrap().shift[1], 5.0);
    assert!(!rig.says("Not checked") && !rig.says("Not proven"));
    assert!(rig.next_frame() > 0.5, "nothing moves any more");

    // Again it is there at once, and nobody is asked a second time.
    let asked = rig.server.get().heard.len();
    rig.click("Close Explode");
    rig.is_together();
    rig.click("Explode");
    assert!(!rig.says("Not checked"));
    assert_eq!(rig.stands().pose(kopf).unwrap().shift[1], 5.0);
    assert_eq!(rig.server.get().heard.len(), asked);
}

#[test]
fn the_slider_goes_from_together_to_apart() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    rig.found();
    let all = rig.up("M6x20_ISO4762");
    rig.slide(0.5);
    let some = rig.up("M6x20_ISO4762");
    assert!(0.3 * all < some && some < 0.7 * all, "{some} of {all}");
    rig.slide(0.0);
    rig.is_together();
    assert!(rig.says("How far apart"), "the card stays");
    rig.slide(1.0);
    assert_eq!(rig.up("M6x20_ISO4762"), all);
}

/// Groups first go apart as they are, and open in the second half of the way.
#[test]
fn groups_can_go_apart_before_the_parts() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    rig.found();
    assert_eq!(rig.app().stage.explode.by, Units::Parts, "the default");
    rig.click("Groups");
    rig.slide(0.5);
    let (kopf, screw) = (rig.up("2101_kopf"), rig.up("M6x20_ISO4762"));
    assert!(
        kopf > 0.0 && (kopf - screw).abs() < 0.2 * kopf,
        "{kopf} {screw}"
    );
    assert!(rig.up("2102_leg") < 0.2 * kopf);
    // Nobody has checked that the head goes on as a whole.
    rig.must_say("Not proven: not every group goes in as one");
    rig.slide(1.0);
    assert!(rig.up("M6x20_ISO4762") > rig.up("2101_kopf") + 5.0);
    assert!(rig.up("2102_leg") > 0.0);
    rig.click("Parts");
    assert!(!rig.says("Not proven"));

    let mut scene = machine(13);
    scene.assemblies[0].groups.clear();
    rig.server.get().rebuilt(scene);
    rig.settle();
    assert!(!rig.says("Groups"), "there are none");
    assert!(rig.says("How far apart"));
}

/// "Show only this" and Explode open one group.
#[test]
fn hidden_parts_do_not_count() {
    let mut rig = Rig::mounted();
    let head = rig.node("head", 0);
    let scene = rig.scene();
    rig.app_mut().only(&scene, head);
    rig.click("Explode");
    let stands = rig.stands();
    let moved: Vec<u32> = stands.moved.iter().map(|m| m.node).collect();
    assert_eq!(moved, [rig.node("M6x20_ISO4762", 0)], "the rest is away");
    let alone = rig.up("M6x20_ISO4762");
    let ctx = rig.h.ctx.clone();
    rig.app_mut().act(&ctx, Action::ShowAll);
    rig.settle();
    assert!(
        rig.up("M6x20_ISO4762") > alone,
        "now it is above all others"
    );
}

/// The camera makes room for the parts and goes back when they do, unless the user has moved it.
#[test]
fn the_picture_holds_what_was_in_it() {
    for theirs in [false, true] {
        let mut rig = Rig::mounted();
        rig.view.get().cramped = true;
        let camera = rig.view.get().camera;
        rig.click("Explode");
        assert_eq!(rig.view.get().fits, [Vec::<u32>::new()], "once");
        let other = Camera {
            height: 400.0,
            ..camera.unwrap()
        };
        rig.view.get().camera = Some(other);
        if theirs {
            rig.click("Fit");
        }
        rig.click("Close Explode");
        let back = if theirs { Some(other) } else { camera };
        assert_eq!(rig.view.get().camera, back, "{theirs}");
    }
    // Room for the ways of all steps is made when they begin.
    let mut rig = Rig::with_steps();
    rig.view.get().cramped = true;
    assert!(rig.view.get().fits.is_empty());
    for _ in 0..2 {
        rig.click("Step on");
        assert_eq!(rig.view.get().fits.len(), 1);
    }
    // Where the agent looks from is not corrected.
    let mut rig = Rig::mounted();
    rig.view.get().cramped = true;
    let camera = rig.view.get().camera.unwrap();
    rig.server.get().say(ServerMsg::Layout(Layout {
        generation: 12,
        request: 1,
        camera: Some(CameraSpec::Exact { camera }),
        apart: Some(ApartSpec::Explode(Explode {
            amount: 1.0,
            by: Units::Parts,
        })),
        ..Layout::default()
    }));
    rig.settle();
    assert!(rig.stands().displaces() && rig.view.get().fits.is_empty());
    // Who looks at a detail goes on looking at it.
    let mut rig = Rig::mounted();
    rig.view.get().outgrown = Some(0);
    rig.click("Explode");
    assert!(rig.view.get().fits.is_empty());
}

/// The same scene, so many times as large.
fn larger(mut scene: Scene, by: f64) -> Scene {
    let grown = |b: &mut BBox| {
        for end in [&mut b.min, &mut b.max] {
            *end = end.map(|x| x * by);
        }
    };
    let mesh = &mut scene.mesh;
    for p in mesh.positions.iter_mut().chain(&mut mesh.edge_points) {
        *p = p.map(|x| x * by as f32);
    }
    for ends in &mut mesh.edge_ends {
        *ends = ends.map(|p| p.map(|x| x * by));
    }
    scene.faces.iter_mut().for_each(|f| grown(&mut f.bbox));
    let boxes = scene.nodes.iter_mut().filter_map(|n| n.bbox.as_mut());
    boxes.for_each(grown);
    scene
}

// Value: protects=who makes a part longer while the parts are apart sees all of it afterwards, with
// each card and without one; fails_when=the camera goes back to where the smaller model filled the
// picture; why_new=seen in a review; seam=none, the real viewport; no_claim=a build of the agent,
// which never moves the camera
#[test]
fn a_model_that_grew_while_it_was_apart_is_in_the_picture_afterwards() {
    for (tuned, next) in [
        (true, "Close Explode"),
        (true, "Mounting"),
        (false, "Close Explode"),
    ] {
        let size = [1280.0, 800.0];
        let mut rig = real(
            FakeServer::with(machine(12)),
            size,
            false,
            Theme::Dark,
            false,
        );
        let ctx = rig.h.ctx.clone();
        rig.app_mut().act(&ctx, Action::Fit);
        rig.settle();
        let height = |rig: &Rig| rig.app().view.camera().unwrap().height;
        let before = height(&rig);
        rig.open("Explode");
        rig.settle();
        if tuned {
            tries(&rig, 13);
        }
        rig.server.get().rebuilt(larger(machine(13), 2.0));
        rig.settle();
        rig.open(next);
        rig.settle();
        let all = rig.app().view.shows_all(&rig.app().look);
        assert_eq!(all, tuned, "{next}");
        if tuned {
            assert!(height(&rig) > 1.5 * before);
        } else {
            assert!(
                (height(&rig) - before).abs() < 1e-6,
                "where the user looked"
            );
        }
        if next == "Mounting" {
            // And that is where it goes back to.
            let now = height(&rig);
            rig.click("Close Mounting");
            rig.settle();
            assert!((height(&rig) - now).abs() < 1e-6);
        }
    }
}

// ---------------------------------------------------------------------------
// What the search says
// ---------------------------------------------------------------------------

#[test]
fn without_an_order_it_still_explodes_but_there_are_no_steps() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    let before = rig.stands();
    let none = no_order(&rig.scene());
    rig.answer(Ok(none));
    rig.must_say("Not proven: no mounting order found");
    assert_eq!(rig.stands(), before);
    rig.click("Mounting");
    rig.must_say("No mounting order found, so there are no steps to show.");
    rig.must_say("Stuck: 2 x 2102_leg");
    rig.must_say("closed by the other one");
    assert!(!rig.says("Play") && !rig.says("Step on"));
    rig.key(Key::Space);
    rig.is_together();
}

/// Whatever went wrong, the parts stay apart and the card says why nothing is checked.
#[test]
fn a_search_without_an_answer_says_why() {
    let kernel = QueryError::Kernel {
        why: "the query process has died".into(),
    };
    for (error, says) in [
        (QueryError::TimeLimit { seconds: 300.0 }, "300 s"),
        (QueryError::TimeLimit { seconds: 300.0 }, "--build-timeout"),
        (
            QueryError::SourceChanged,
            "the source has changed, show it again",
        ),
        (kernel, "the query process has died"),
    ] {
        let mut rig = Rig::mounted();
        rig.click("Explode");
        let before = rig.stands();
        rig.answer(Err(error.clone()));
        rig.must_say("Not checked: ");
        rig.must_say(says);
        assert_eq!(rig.stands(), before);
        assert!(before.displaces());
        rig.click("Mounting");
        rig.must_say("There are no steps to show: ");
        rig.must_say(says);
        rig.is_together();
        if error == QueryError::SourceChanged {
            rig.click("Show it again");
            assert!(rig.server.get().heard.contains(&ClientMsg::Reload));
        }
        // Another try is another question.
        let (first, _) = rig.asked();
        rig.click("Close Mounting");
        rig.click("Mounting");
        rig.must_say("Working out the mounting order…");
        assert!(rig.asked().0 > first);
    }
}

/// `datum configure` has no such option.
#[test]
fn without_an_agent_nobody_is_told_of_the_option_for_more_time() {
    let mut server = FakeServer::with(machine(12));
    server.agent = AgentLink::Absent;
    let mut rig = Rig::new(server);
    rig.click("Explode");
    rig.answer(Err(QueryError::TimeLimit { seconds: 300.0 }));
    rig.must_say("Not checked: it took longer than 300 s.");
    assert!(!rig.says("--build-timeout"));
}

/// An answer for another scene would move parts anywhere.
#[test]
fn an_answer_that_does_not_fit_the_scene_is_none() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    let mut other = order(&rig.scene());
    other.nodes += 1;
    rig.answer(Ok(other));
    rig.must_say("Not checked: the server answered something else");
}

/// A part whose way in is no straight line leaves some other way, and that is nobody's proof.
#[test]
fn a_part_that_does_not_go_in_like_this_is_said() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    let mut order = order(&rig.scene());
    order.assemblies[0].ways[3].checked = false;
    rig.answer(Ok(order));
    rig.must_say("Not proven: not every part goes in this way");
    // Of the groups that is another matter.
    rig.click("Groups");
    rig.must_say("Not proven: not every group goes in as one");
}

#[test]
fn closing_the_cards_stops_the_search() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    let (first, _) = rig.asked();
    // The other card needs the same.
    rig.click("Mounting");
    rig.must_say("Working out the mounting order…");
    assert_eq!((rig.asked().0, rig.cancelled()), (first, vec![]));
    rig.click("Close Mounting");
    assert_eq!(rig.cancelled(), [first]);
    rig.is_together();
    // It was already on its way.
    let result = Ok(Answer::Mounting(order(&rig.scene())));
    let late = ServerMsg::Answer {
        request: first,
        result,
    };
    rig.server.get().say(late);
    rig.settle();
    rig.click("Explode");
    rig.must_say("Not checked yet");
    assert!(rig.asked().0 > first);
    // One that has its answer is not taken back.
    rig.found();
    rig.click("Close Explode");
    assert_eq!(rig.cancelled(), [first]);
}

#[test]
fn a_lost_connection_asks_again() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    let (first, _) = rig.asked();
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    rig.must_say("The mounting order follows when the connection is back.");
    rig.server.get().down = false;
    while !rig.app().link.online() {
        rig.settle();
    }
    rig.settle();
    assert!(rig.asked().0 > first);
    assert!(rig.stands().displaces(), "it stayed as it was");
    rig.found();
    assert!(!rig.says("Not checked"));
}

// ---------------------------------------------------------------------------
// Mounting
// ---------------------------------------------------------------------------

/// From the first step to the last: what is not in yet is not there, what moves is marked, and at
/// the end everything is where it was, with what the machine stands on.
#[test]
fn the_steps_play_to_the_end() {
    let mut rig = Rig::mounted();
    rig.click("Mounting");
    rig.must_say("Working out the mounting order…");
    assert!(!rig.says("Play"));
    rig.is_together();
    rig.found();
    rig.must_say("4 steps. Press play, or choose one.");
    rig.must_say("Checked: the way in of every part.");
    rig.must_say("Not checked here: joints, loads, motion.");
    rig.is_together();

    rig.click("Play");
    let mut seen: Vec<(u32, String)> = Vec::new();
    let mut waited = false;
    while rig.app().stage.player.runs() {
        let Some(ApartWhy::Step {
            step, done, text, ..
        }) = rig.app().stage.seen().map(|a| a.why)
        else {
            panic!("a step is shown");
        };
        if seen.last().is_none_or(|(s, _)| *s != step) {
            seen.push((step, text));
        }
        assert!(rig.hidden().contains(&"table".into()));
        if step == 2 && done > 0.0 && done < 1.0 {
            assert_eq!(rig.marked(), ["2101_kopf"]);
            assert_eq!(rig.hidden(), ["M6x20_ISO4762", "table"]);
            let up = rig.up("2101_kopf");
            assert!(0.0 < up && up < 50.0, "{up}");
            assert_eq!(rig.next_frame(), 0.0);
        }
        if step == 2 && done == 1.0 {
            // While all parts rest no frame is drawn for them.
            waited |= rig.next_frame() > 0.0;
        }
        rig.h.step();
    }
    assert!(waited);
    let steps: Vec<&str> = seen.iter().map(|(_, text)| text.as_str()).collect();
    assert_eq!(steps, STEPS);
    rig.settle();
    rig.is_together();
    rig.must_say("Step 4 of 4");
    assert!(rig.next_frame() > 0.5);

    // Again, from the beginning.
    rig.click("Play");
    assert_eq!(rig.app().stage.player.step(), Some(0));
}

#[test]
fn one_can_pause_and_go_step_by_step() {
    let mut rig = Rig::with_steps();
    assert!(rig.is_off("Step back"));
    rig.click("Step on");
    rig.must_say("Step 1 of 4");
    assert_eq!(rig.play_out(), 0, "there is nothing that moves");
    assert_eq!(rig.marked(), ["2100_base"]);

    rig.stop_in_the_middle();
    let up = rig.up("2102_leg");
    assert!(0.0 < up && up < 90.0, "{up}");
    rig.settle();
    assert_eq!(rig.up("2102_leg"), up, "it stands still");
    assert!(rig.next_frame() > 0.5);
    rig.click("Play");
    while rig.app().stage.player.step() != Some(3) {
        rig.h.step();
    }
    rig.click("Pause");
    let (_, done) = rig
        .app()
        .stage
        .player
        .at(&order(&rig.scene()).assemblies[0].steps)
        .unwrap();
    assert!(
        0.0 < done && done < 1.0 && !rig.app().stage.player.runs(),
        "{done}"
    );
    rig.click("Play");
    rig.play_out();
    rig.settle();
    rig.is_together();

    // One step back is as it was after the step before.
    assert!(rig.is_off("Step on"));
    rig.click("Step back");
    rig.must_say("Step 3 of 4");
    assert_eq!(rig.hidden(), ["M6x20_ISO4762", "table"]);
    assert!(rig.stands().moved.is_empty());
    // A step of the list plays, and waits.
    rig.click("2  Lower both 2102_leg onto 2100_base, 90 mm down");
    rig.play_out();
    rig.settle();
    rig.must_say("Step 2 of 4");
    assert_eq!(rig.hidden(), ["2101_kopf", "M6x20_ISO4762", "table"]);
    rig.click("Step back");
    rig.click("Step back");
    rig.must_say("Press play, or choose one.");
    rig.is_together();
}

#[test]
fn the_keyboard_does_it_too() {
    let mut rig = Rig::mounted();
    rig.key(Key::E);
    assert!(rig.stands().displaces());
    rig.key(Key::B);
    rig.found();
    rig.is_together();
    rig.key(Key::ArrowRight);
    rig.key(Key::ArrowRight);
    rig.play_out();
    rig.must_say("Step 2 of 4");
    rig.key(Key::ArrowLeft);
    rig.must_say("Step 1 of 4");
    rig.key(Key::Space);
    assert!(rig.app().stage.player.runs());
    rig.key(Key::Space);
    assert!(!rig.app().stage.player.runs());
    // Somebody writes: the keys are letters.
    rig.type_message("a b");
    rig.key(Key::Space);
    assert!(!rig.app().stage.player.runs());
    let ctx = rig.h.ctx.clone();
    ctx.memory_mut(|m| m.stop_text_input());
    rig.settle();
    rig.key(Key::B);
    assert_eq!(rig.app().stage.tool, None);
    rig.is_together();
}

/// The nodes have other numbers in the next build, and its order may be another one.
#[test]
fn a_rebuild_while_it_plays_puts_everything_back() {
    let mut rig = Rig::with_steps();
    rig.click("Play");
    rig.settle();
    rig.server.get().rebuilt(machine(13));
    rig.settle();
    rig.must_say("Build 13 is here. The mounting starts again, all parts are in place.");
    rig.is_together();
    assert!(!rig.app().stage.player.runs());
    rig.must_say("Working out the mounting order…");
    assert_eq!(rig.asked().1, 13);
    rig.found();
    rig.must_say("4 steps. Press play, or choose one.");
    rig.is_together();
}

/// Of what is still being asked the server is told that nobody needs it, and the answer is for
/// the build it was asked for.
#[test]
fn an_explosion_outlives_a_rebuild_and_asks_for_the_new_one() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    rig.slide(0.5);
    let (first, _) = rig.asked();
    let up = rig.up("2101_kopf");
    let result = Ok(Answer::Mounting(order(&rig.scene())));
    {
        let mut server = rig.server.get();
        server.rebuilt(machine(13));
        server.say(ServerMsg::Answer {
            request: first,
            result,
        });
    }
    rig.settle();
    assert_eq!(rig.up("2101_kopf"), up);
    rig.must_say("Not checked yet");
    let (second, build) = rig.asked();
    assert!(second > first && build == 13);
    rig.found();
    assert!(!rig.says("Not checked"));

    // Another design has nothing to do with it, and nobody knows its order.
    rig.server.get().open("other.datum");
    rig.settle();
    assert_eq!(rig.app().stage.tool, None);
    let other = Scene {
        title: "other.datum".into(),
        ..machine(14)
    };
    rig.server.get().rebuilt(other);
    rig.settle();
    rig.click("Explode");
    rig.must_say("Not checked yet");
    assert_eq!(rig.asked().1, 14);
}

// Value: protects=dragging a value while the parts are apart is as quick as else: they stay apart,
// and the search for the order, which takes longer than a build, starts once when the user has let
// go and the last build is there; fails_when=every live build starts it anew, or it never comes;
// why_new=live parameters and the exploded view are new to each other
#[test]
fn the_order_is_asked_for_once_the_user_has_let_go() {
    let mut server = FakeServer::with(machine(12));
    server.params = Some(parameters::params());
    if let BuildState::Done { seconds, .. } = &mut server.build.state {
        *seconds = 0.4;
    }
    let mut rig = Rig::new(server);
    rig.click("Explode");
    rig.slide(0.5);
    let up = rig.up("2101_kopf");
    rig.click("Parameters (1 set)");
    let finger = Finger::down(&mut rig, 0.3);
    for (generation, x) in [(13, 0.4), (14, 0.5)] {
        finger.to(&mut rig, x);
        started(&mut rig);
        rig.server.get().rebuilt(machine(generation));
        frames(&mut rig, 2);
        assert_eq!(rig.scene().generation, generation);
        assert_eq!(rig.up("2101_kopf"), up, "still apart");
        assert_eq!(questions(&rig), [12], "build {generation}");
    }
    finger.up(&mut rig, 0.7);
    assert_eq!(questions(&rig), [12], "the last build is still to come");
    started(&mut rig);
    rig.server.get().rebuilt(machine(15));
    rig.settle();
    rig.settle();
    assert_eq!(questions(&rig), [12, 15]);
    assert_eq!(rig.up("2101_kopf"), up);
}

/// Another page, or the agent, tries a value: build `generation` runs.
fn tries(rig: &Rig, generation: u64) {
    let mut server = rig.server.get();
    server.build.generation = generation - 1;
    server.tuning();
}

/// And is there.
fn tried(rig: &Rig, scene: Scene) {
    let value = ParamChange {
        name: "width".into(),
        source: None,
        from: Some("100mm".into()),
        to: "120mm".into(),
        formula: None,
    };
    rig.server.get().rebuilt_with(scene, value);
}

/// The builds whose mounting order was asked for.
fn questions(rig: &Rig) -> Vec<u64> {
    let of_order = |m: &ClientMsg| match m {
        ClientMsg::Query {
            query: Query::Mounting,
            generation,
            ..
        } => Some(*generation),
        _ => None,
    };
    let server = rig.server.get();
    server.heard.iter().filter_map(of_order).collect()
}

// Value: protects=the part one is changing stays in sight: while values are tried the parts leave
// along the ways that were found last, marked as not checked, on the card and to the agent, until
// the new order is there; fails_when=every build falls back to the connectors, where a part may go
// out of sight, or the old ways pass for checked; why_new=seen in a review; no_claim=which part a
// way belongs to (datum-view-proto tests/mounting.rs)
#[test]
fn the_ways_stay_as_they_were_while_values_are_tried() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    rig.found();
    let kopf = rig.node("2101_kopf", 0);
    let aside = |a: &Arrangement| a.pose(kopf).map(|p| p.shift[1]);
    assert_eq!(
        aside(&rig.stands()),
        Some(5.0),
        "not where its connector leads"
    );
    let earlier = "As before the change, not checked for it yet.";
    for generation in [13, 14] {
        rig.view.get().stands.clear();
        tries(&rig, generation);
        rig.h.step();
        tried(&rig, machine(generation));
        frames(&mut rig, 2);
        assert_eq!(rig.scene().generation, generation);
        let stands: Vec<_> = rig.view.get().stands.iter().map(aside).collect();
        assert!(!stands.is_empty() && stands.iter().all(|y| *y == Some(5.0)));
        rig.must_say(earlier);
    }
    rig.type_message("this one");
    rig.click("Send");
    let apart = rig.server.get().sent().last().unwrap().view.apart.clone();
    let ApartWhy::Explode { standing, .. } = apart.unwrap().why else {
        panic!("it is an explosion")
    };
    assert_eq!(standing, Standing::Earlier);

    // What is found for this build counts, whatever was known.
    rig.settle();
    assert_eq!(rig.asked().1, 14);
    rig.must_say(earlier);
    let mut order = order(&rig.scene());
    order.assemblies[0].ways[3].first = [0.0, 9.0, 0.0];
    rig.answer(Ok(order));
    assert_eq!(aside(&rig.stands()), Some(9.0));
    assert!(!rig.says(earlier) && !rig.says("Not checked"));
    // Nor do they go over to another design, or to one of the same name on another server.
    for restart in [false, true] {
        if restart {
            let mut other = FakeServer::with(machine(12));
            other.session = 2;
            rig.server.get().restart(other);
            while !rig.app().link.online() {
                rig.settle();
            }
        } else {
            rig.server.get().open("other.datum");
            rig.settle();
            rig.server.get().rebuilt(machine(15));
            rig.settle();
            rig.click("Explode");
        }
        rig.settle();
        rig.settle();
        rig.must_say("Not checked yet.");
        assert_eq!(aside(&rig.stands()), Some(0.0));
        rig.found();
        assert_eq!(aside(&rig.stands()), Some(5.0));
    }
}

// Value: protects=a search that nobody needs costs nothing, also while a build is awaited, and none
// is begun for a build that is about to be replaced, whoever changes the values; yet once it is
// quiet the order comes, also when the last values fail; fails_when=the page only looks at its own
// slider, or holds back the word that it needs no answer; why_new=seen in a review;
// seam=FakeServer; no_claim=what the server does with it (serve/query.rs)
#[test]
fn the_order_is_asked_for_when_it_is_quiet_and_taken_back_at_once() {
    let mut server = FakeServer::with(machine(12));
    server.params = Some(parameters::params());
    let mut rig = Rig::new(server);
    rig.click("Explode");
    let (first, _) = rig.asked();
    rig.click("Parameters (1 set)");
    let finger = Finger::down(&mut rig, 0.3);
    finger.up(&mut rig, 0.6);
    assert!(rig.app().params_panel.waiting().is_some());
    assert!(
        rig.cancelled().is_empty(),
        "somebody still looks at that build"
    );
    rig.click("Close Explode");
    assert_eq!(rig.cancelled(), [first]);

    // Somebody else drags a value.
    let mut rig = Rig::mounted();
    rig.click("Explode");
    let settled = "The mounting order follows when the values are settled.";
    for generation in [13, 14, 15] {
        tries(&rig, generation);
        rig.h.step();
        if generation > 13 {
            rig.must_say(settled);
        }
        tried(&rig, machine(generation));
        frames(&mut rig, 2);
        assert_eq!(rig.scene().generation, generation);
        assert_eq!(questions(&rig), [12]);
        rig.must_say(settled);
        assert!(!rig.says("Working out"));
    }
    // The last ones fail, so this one stays.
    tries(&rig, 16);
    frames(&mut rig, 6);
    rig.must_say(settled);
    rig.server.get().failed();
    frames(&mut rig, 2);
    assert_eq!(questions(&rig), [12]);
    frames(&mut rig, 4);
    assert_eq!(questions(&rig), [12, 15]);
    rig.must_say("Working out the mounting order…");
    // The agent shows its source: that build comes to its end, and then it is asked at once.
    rig.server
        .get()
        .status(status(17, states::running(), Some(15)));
    rig.click("Close Explode");
    rig.click("Explode");
    rig.must_say("The mounting order follows when the build is done.");
    assert_eq!(questions(&rig), [12, 15]);
    rig.server.get().rebuilt(machine(17));
    frames(&mut rig, 2);
    assert_eq!(questions(&rig), [12, 15, 17]);
}

// Value: protects=nothing new stands where it does not belong while the parts are apart, and nobody
// is told of parts that are not there; fails_when=a finished part of the running build is drawn in
// its place in the design between the displaced ones
#[test]
fn new_parts_wait_for_the_build_while_the_others_are_apart() {
    let mut rig = Rig::mounted();
    let running = |generation| status(generation, states::running(), Some(12));
    rig.server.get().status(running(13));
    rig.server.get().early("2101_kopf", &body(1.0));
    wait(&mut rig);
    assert_eq!(shown(&rig).len(), 1);
    rig.must_say("1 new part here");
    rig.open("Explode");
    rig.slide(0.5);
    assert_eq!(shown(&rig).len(), 0);
    rig.server.get().early("2101_kopf", &body(2.0));
    wait(&mut rig);
    assert_eq!(shown(&rig).len(), 0);
    assert!(!rig.says("new part here"));
}

/// The machine, and beside it a foot with a pin that does not go in.
fn two_machines() -> (Scene, Mountings) {
    let mut b = Build { scene: machine(12) };
    let two = b.node(None, NodeRole::Group, "kopf_assembly", "assembly");
    let foot = b.node(Some(two), NodeRole::Part, "2200_foot", "box");
    b.cuboid(foot, [200.0, 0.0, 0.0], [220.0, 20.0, 5.0]);
    let pin = b.node(Some(two), NodeRole::Part, "2201_pin", "box");
    b.cuboid(pin, [205.0, 5.0, 5.0], [215.0, 15.0, 30.0]);
    let mut scene = b.scene;
    scene.assemblies.push(Assembly {
        node: two,
        ways: vec![
            Way {
                node: foot,
                ..Way::default()
            },
            Way {
                node: pin,
                onto: Some(foot),
                out: Some(UP),
                ..Way::default()
            },
        ],
        ..Assembly::default()
    });
    let mut known = order(&scene);
    known.assemblies.push(Mounting {
        assembly: two,
        no_order: Some(NoOrder {
            why: "The pin is wider than its hole.".into(),
            stuck: vec![pin],
        }),
        ..Mounting::default()
    });
    (scene, known)
}

/// Several assemblies: each has its own steps, and while one is mounted the other is away.
#[test]
fn one_of_several_assemblies_is_chosen() {
    let (scene, known) = two_machines();
    let mut rig = Rig::new(FakeServer::with(scene));
    rig.click("Mounting");
    rig.answer(Ok(known));
    rig.click("Step on");
    assert!(rig.hidden().contains(&"2201_pin".into()));
    rig.click("kopf_assembly (1) ▾");
    rig.click("kopf_assembly (2)");
    rig.is_together();
    rig.must_say("Stuck: 2201_pin");
    rig.must_say("wider than its hole");
    rig.click("kopf_assembly (2) ▾");
    rig.click("kopf_assembly (1)");
    rig.must_say("4 steps");
    // One of them without an order is enough to say so.
    rig.click("Explode");
    rig.must_say("Not proven: no mounting order found");
}

/// What was chosen in one design says nothing about the next, which may not even have it.
#[test]
fn another_design_begins_with_its_first_assembly_and_with_parts() {
    let (scene, known) = two_machines();
    let mut rig = Rig::new(FakeServer::with(scene));
    rig.click("Explode");
    rig.click("Groups");
    rig.click("Mounting");
    rig.answer(Ok(known));
    rig.click("kopf_assembly (1) ▾");
    rig.click("kopf_assembly (2)");

    let mut other = machine(13);
    other.title = "other.datum".into();
    other.assemblies[0].groups.clear();
    rig.server.get().open("other.datum");
    rig.settle();
    rig.server.get().rebuilt(other);
    rig.settle();
    rig.click("Mounting");
    rig.found();
    rig.must_say("4 steps. Press play, or choose one.");
    rig.click("Explode");
    assert!(!rig.says("Groups"));
    let all = rig.up("2101_kopf");
    rig.slide(0.5);
    let half = rig.up("2101_kopf");
    assert!(
        half < 0.6 * all,
        "all of the slider counts: {half} of {all}"
    );
}

// ---------------------------------------------------------------------------
// The other tools
// ---------------------------------------------------------------------------

#[test]
fn one_part_is_not_taken_apart_and_the_buttons_say_so() {
    let mut scene = machine(12);
    scene.assemblies.clear();
    let mut one = Build::default();
    let part = one.node(None, NodeRole::Part, "2100_base", "box");
    one.cuboid(part, [0.0; 3], [10.0; 3]);
    one.scene.generation = 12;
    for (scene, why) in [
        (one.scene, "There is one part only"),
        (scene, "The parts are not put together to an assembly"),
    ] {
        let mut rig = Rig::new(FakeServer::with(scene));
        for tool in ["Explode", "Mounting"] {
            assert!(rig.is_off(tool));
            assert!(!rig.says(why));
            rig.point_at(rig.h.get_by_label(tool).rect().center());
            rig.settle();
            rig.must_say(why);
            rig.point_at(egui::pos2(5.0, 795.0));
        }
        for key in [Key::E, Key::B] {
            rig.key(key);
            assert_eq!(rig.app().stage.tool, None);
            rig.must_say(why);
        }
        assert!(rig.server.get().last_query().is_none());
    }
}

#[test]
fn nothing_is_measured_or_cut_while_the_parts_are_apart() {
    let mut rig = Rig::mounted();
    rig.click("Section");
    rig.click("Explode");
    assert!(!rig.app().section.on, "it makes room");
    assert!(rig.view.get().look.section.is_none());
    for (tool, key) in [("Measure", Key::M), ("Section", Key::S)] {
        assert!(rig.is_off(tool));
        rig.point_at(rig.h.get_by_label(tool).rect().center());
        rig.settle();
        rig.must_say("Not while the parts are pulled apart. Close Explode first");
        rig.point_at(egui::pos2(5.0, 795.0));
        rig.key(key);
        assert!(!rig.app().measure.on && !rig.app().section.on);
        rig.must_say("Close Explode first.");
    }
    // Together again there is nothing in the way.
    rig.slide(0.0);
    assert!(!rig.is_off("Measure"));
    rig.click("Section");
    assert!(rig.app().section.on);
    assert_eq!(rig.app().stage.tool, None);
    // Right after it the parts are where a cut would find them.
    rig.key(Key::E);
    rig.h.key_press(Key::E);
    rig.h.key_press(Key::S);
    rig.h.step();
    rig.h.step();
    assert!(rig.app().section.on);
    rig.is_together();

    rig.click("Mounting");
    rig.found();
    assert!(!rig.is_off("Section"), "nothing has begun");
    rig.click("Step on");
    rig.stop_in_the_middle();
    rig.point_at(rig.h.get_by_label("Section").rect().center());
    rig.settle();
    rig.must_say("Not while parts are on their way in.");
    rig.key(Key::S);
    assert!(!rig.app().section.on);
    // At rest everything that is there is in its place.
    rig.click("Play");
    assert!(rig.is_off("Section"));
    rig.click("Step on");
    rig.play_out();
    rig.settle();
    assert!(!rig.hidden().is_empty() && !rig.is_off("Section"));
    rig.click("Section");
    assert!(rig.app().section.on);
    assert_eq!(rig.app().stage.tool, None, "all of the machine is cut");
    rig.is_together();
}

/// What was measured is measured on the assembled machine.
#[test]
fn results_of_measuring_are_away_while_the_parts_are_apart() {
    let mut rig = Rig::mounted();
    rig.click("Measure");
    rig.click("Things");
    rig.hit("2101_kopf", 0, "");
    rig.hit("2100_base", 0, "");
    rig.click("Stop measuring");
    assert_eq!(rig.view.get().look.dimensions.len(), 1);
    rig.must_say("1 measurement");
    rig.click("Explode");
    assert!(rig.view.get().look.dimensions.is_empty());
    assert!(!rig.says("1 measurement"));
    rig.click("Close Explode");
    assert_eq!(rig.view.get().look.dimensions.len(), 1);
    rig.must_say("1 measurement");
}

// ---------------------------------------------------------------------------
// The agent
// ---------------------------------------------------------------------------

/// A message holds what the user saw: also what each click met it with.
#[test]
fn messages_carry_the_parts_as_they_stood() {
    let mut rig = Rig::mounted();
    rig.click("Explode");
    rig.slide(0.5);
    let stands = rig.stands();
    rig.hit("2101_kopf", 0, "");
    rig.slide(1.0);
    rig.type_message("make this thicker");
    rig.click("Send");
    let sent = rig.server.get().sent()[0].clone();
    let apart = sent.view.apart.expect("the view says so");
    apart.check(rig.scene().nodes.len()).unwrap();
    assert_eq!(apart.arrangement, rig.stands());
    let ApartWhy::Explode { explode, standing } = apart.why else {
        panic!("{:?}", apart.why);
    };
    assert_eq!((explode.amount, explode.by), (1.0, Units::Parts));
    assert_eq!(standing, Standing::NotChecked);
    let click = sent.picks[0].view.as_ref().unwrap().apart.as_ref();
    let click = click.expect("the click too");
    assert_eq!(click.arrangement, stands, "as it was at the click");

    rig.click("Mounting");
    rig.found();
    rig.click("Step on");
    rig.stop_in_the_middle();
    rig.type_message("is this leg straight?");
    rig.click("Send");
    let sent = rig.server.get().sent()[1].clone();
    let apart = sent.view.apart.expect("the view says so");
    apart.check(rig.scene().nodes.len()).unwrap();
    assert_eq!(apart.arrangement, rig.stands());
    let ApartWhy::Step {
        step,
        of,
        done,
        text,
        assembly,
    } = apart.why
    else {
        panic!("{:?}", apart.why);
    };
    assert_eq!((assembly, step, of), (0, 1, 4));
    assert!(0.0 < done && done < 1.0, "{done}");
    assert_eq!(text, STEPS[1]);

    rig.click("Close Mounting");
    rig.type_message("thanks");
    rig.click("Send");
    assert_eq!(rig.server.get().sent()[2].view.apart, None);
}

#[test]
fn the_agent_pulls_the_parts_apart_and_the_user_has_the_last_word() {
    let mut rig = Rig::mounted();
    let explode = Explode {
        amount: 0.5,
        by: Units::Groups,
    };
    let layout = Layout {
        generation: 12,
        request: 1,
        apart: Some(ApartSpec::Explode(explode)),
        ..Layout::default()
    };
    rig.server.get().say(ServerMsg::Layout(layout.clone()));
    rig.settle();
    assert_eq!(rig.app().stage.explode, explode);
    assert!(rig.up("2101_kopf") > 0.0);
    rig.must_say("Not checked yet");
    // The same again, as with every new build and connection.
    rig.click("Parts");
    rig.slide(1.0);
    rig.server.get().say(ServerMsg::Layout(layout.clone()));
    rig.settle();
    assert_eq!(rig.app().stage.explode.amount, 1.0);
    rig.click("Close Explode");
    rig.server.get().say(ServerMsg::Layout(layout.clone()));
    rig.settle();
    rig.is_together();
    // A new one counts, and one that says nothing of it shows the machine as it is.
    for (request, apart) in [(2, layout.apart), (3, None)] {
        let next = Layout {
            request,
            apart,
            ..layout.clone()
        };
        rig.server.get().say(ServerMsg::Layout(next));
        rig.settle();
        assert_eq!(rig.stands().displaces(), apart.is_some());
        assert_eq!(rig.app().stage.tool.is_some(), apart.is_some());
    }
}

/// The step is shown as soon as the order is known, as it is when it is done.
#[test]
fn the_agent_shows_a_step() {
    let mut rig = Rig::mounted();
    let layout = |request, step| {
        ServerMsg::Layout(Layout {
            generation: 12,
            request,
            apart: Some(ApartSpec::Step { assembly: 0, step }),
            ..Layout::default()
        })
    };
    rig.server.get().say(layout(1, 2));
    rig.settle();
    rig.must_say("Working out the mounting order…");
    rig.is_together();
    rig.found();
    rig.must_say("Step 3 of 4");
    assert_eq!(rig.hidden(), ["M6x20_ISO4762", "table"]);
    assert!(rig.stands().moved.is_empty());
    assert!(!rig.app().stage.player.runs());
    // The next one is known at once, and one past the last is the last.
    rig.server.get().say(layout(2, 0));
    rig.settle();
    rig.must_say("Step 1 of 4");
    rig.server.get().say(layout(3, 40));
    rig.settle();
    rig.must_say("Step 4 of 4");
    rig.is_together();
    // The user goes on from there, and the same request does not take them back.
    rig.click("Step back");
    rig.server.get().say(layout(3, 40));
    rig.settle();
    rig.must_say("Step 3 of 4");
    // A new build has other steps: the server says it again, and nothing is shown of it.
    rig.server.get().rebuilt(machine(13));
    let again = Layout {
        generation: 13,
        request: 3,
        apart: Some(ApartSpec::Step {
            assembly: 0,
            step: 40,
        }),
        ..Layout::default()
    };
    rig.server.get().say(ServerMsg::Layout(again));
    rig.settle();
    rig.found();
    rig.must_say("4 steps. Press play, or choose one.");
    rig.is_together();
}

// ---------------------------------------------------------------------------
// On a phone
// ---------------------------------------------------------------------------

/// The cards leave most of the model to be seen, nothing lies over anything else, and all of it is
/// large enough for a finger.
#[test]
fn both_cards_can_be_used_on_a_phone() {
    use super::super::mounting::cards::{EXPLODE, MOUNTING};
    let place = super::super::overlay::place_of;
    for size in [
        [360.0, 600.0],
        [390.0, 760.0],
        [844.0, 390.0],
        [820.0, 1100.0],
    ] {
        for only in [false, true] {
            let mut rig = Rig::touched(FakeServer::with(machine(12)), size, Theme::Light);
            if only {
                rig.key(Key::O);
            }
            let what = format!("{size:?}, model only: {only}");
            let checks = |rig: &Rig, id: &str, share: f32| {
                let view = rig.app().view_rect;
                let card = place(&rig.h.ctx, id).expect("the card");
                let tools = place(&rig.h.ctx, "toolbar").expect("the tools");
                assert!(
                    view.expand(1.5).contains_rect(card),
                    "{what}: {card} in {view}"
                );
                assert!(
                    !card.shrink(1.0).intersects(tools),
                    "{what}: {card} on {tools}"
                );
                let taken = card.intersect(view).area() / view.area();
                assert!(taken < share, "{what}: {id} takes {taken}");
                let buttons = rig.h.query_all_by_role(egui::accesskit::Role::Button);
                for b in buttons.filter(|b| card.contains_rect(b.rect())) {
                    let r = b.rect();
                    let name = b.accesskit_node().label().unwrap_or_default();
                    assert!(
                        r.height() >= 32.0 && r.width() >= 36.0,
                        "{what}: {name} {r}"
                    );
                }
            };
            rig.open("Explode");
            checks(&rig, EXPLODE, 0.35);
            rig.found();
            checks(&rig, EXPLODE, 0.3);
            assert!(rig.stands().displaces());
            rig.open("Mounting");
            checks(&rig, MOUNTING, 0.4);
            rig.click("Step on");
            rig.click("Step on");
            rig.play_out();
            rig.settle();
            checks(&rig, MOUNTING, 0.35);
            if !rig.says("Hide the list of steps") {
                rig.list();
                checks(&rig, MOUNTING, 0.65);
                rig.click("3  Lower 2101_kopf onto 2102_leg, 50 mm down");
                assert!(!rig.says("Hide the list of steps"), "one wants to see it");
            }
            rig.click("Close Mounting");
            rig.is_together();
        }
    }
}

/// The app with the real 3D view; `drawn`: and a graphics device that both draw with.
fn real(server: FakeServer, size: [f32; 2], touch: bool, theme: Theme, drawn: bool) -> Rig {
    use egui_kittest::wgpu as gpu;
    let mut viewport = crate::viewport::Viewport::new();
    let mut builder = Harness::builder();
    if drawn {
        let state = gpu::create_render_state(gpu::default_wgpu_setup(), Default::default());
        viewport.attach_gpu(state.clone());
        builder = builder.renderer(gpu::WgpuTestRenderer::from_render_state(state));
    }
    let server = Server::new(server);
    let app = ViewerApp::with(
        Link::new("ws://test/ws".into(), server.dial()),
        Box::new(viewport),
        Box::new(|ctx| ctx.input(|i| i.time)),
        "tab".into(),
    );
    let h = builder
        .with_size(size)
        .with_theme(theme)
        .with_context_setup(super::super::theme::install)
        .build_ui_state(
            |ui, app: &mut ViewerApp| {
                app.listen(ui.ctx());
                app.window(ui);
            },
            app,
        );
    let (view, hidden) = (View::default(), Rc::default());
    let mut rig = Rig {
        h,
        server,
        view,
        hidden,
    };
    let ctx = rig.h.ctx.clone();
    rig.app_mut().use_fingers(&ctx, touch);
    (0..6).for_each(|_| rig.settle());
    rig
}

/// Wherever a part goes, it is in the picture and under none of the cards.
#[test]
fn the_cards_leave_the_parts_to_be_seen() {
    for (size, touch) in [
        ([1280.0, 800.0], false),
        ([1700.0, 950.0], false),
        ([390.0, 760.0], true),
        ([360.0, 600.0], true),
        ([844.0, 390.0], true),
        ([820.0, 1100.0], true),
    ] {
        let mut rig = real(
            FakeServer::with(machine(12)),
            size,
            touch,
            Theme::Dark,
            false,
        );
        let ctx = rig.h.ctx.clone();
        rig.app_mut().act(&ctx, Action::Fit);
        rig.settle();
        let clear = |rig: &Rig| rig.app().view.shows_clear(&rig.app().look);
        // Where it looks from, and how much it shows.
        let stands = |rig: &Rig| {
            let c = rig.app().view.camera().unwrap();
            [c.eye[0], c.eye[1], c.eye[2], c.height]
        };
        let before = stands(&rig);
        rig.open("Explode");
        rig.settle();
        assert!(clear(&rig), "{size:?}: pulled apart");
        rig.found();
        assert!(clear(&rig), "{size:?}: along the checked ways");
        rig.click("Close Explode");
        rig.settle();
        let is_back = |rig: &Rig| {
            let after = stands(rig);
            let same = before.iter().zip(after).all(|(a, b)| (a - b).abs() < 1e-6);
            assert!(same, "{size:?}: {after:?} is not {before:?} again");
        };
        is_back(&rig);

        rig.open("Mounting");
        rig.click("Play");
        for _ in 0..200 {
            assert!(clear(&rig), "{size:?}: {:?}", rig.app().stage.player);
            rig.h.step();
        }
        assert!(!rig.app().stage.player.runs());
        rig.open("Explode");
        rig.settle();
        assert!(clear(&rig), "{size:?}: from one card to the other");
        rig.click("Close Explode");
        rig.settle();
        is_back(&rig);

        // The agent looks at all of it from another side, or at one step.
        let layout = |request, view, apart| {
            ServerMsg::Layout(Layout {
                generation: 12,
                request,
                camera: Some(CameraSpec::Named {
                    name: view,
                    fit: vec![],
                }),
                apart: Some(apart),
                ..Layout::default()
            })
        };
        let explode = ApartSpec::Explode(Explode {
            amount: 1.0,
            by: Units::Groups,
        });
        let front = layout(1, NamedView::Front, explode);
        rig.server.get().say(front);
        rig.settle();
        assert!(clear(&rig), "{size:?}: as the agent wants it");
        let step = ApartSpec::Step {
            assembly: 0,
            step: 2,
        };
        rig.server.get().say(layout(2, NamedView::Iso, step));
        rig.settle();
        assert!(clear(&rig), "{size:?}: a step of the agent");
    }
}

/// Who had everything in the picture has it there with the next card too, wherever the parts were
/// on their way in between.
#[test]
fn from_one_card_to_the_next_all_stays_in_the_picture() {
    let size = [1280.0, 800.0];
    let rig = || {
        let server = FakeServer::with(machine(12));
        let mut rig = real(server, size, false, Theme::Dark, false);
        let ctx = rig.h.ctx.clone();
        rig.app_mut().act(&ctx, Action::Fit);
        rig.settle();
        rig
    };
    let clear = |rig: &Rig| rig.app().view.shows_clear(&rig.app().look);
    let mut steps = rig();
    steps.open("Mounting");
    steps.found();
    for step in 0..4 {
        steps.stop_in_the_middle();
        assert_eq!(steps.app().stage.player.step(), Some(step));
        steps.open("Explode");
        steps.settle();
        assert!(clear(&steps), "from the middle of step {step}");
        steps.open("Mounting");
        for _ in 0..=step {
            steps.click("Step on");
        }
    }

    // The agent does not look before it goes on.
    let layout = |request, apart| {
        ServerMsg::Layout(Layout {
            generation: 12,
            request,
            apart: Some(apart),
            ..Layout::default()
        })
    };
    let step = ApartSpec::Step {
        assembly: 0,
        step: 0,
    };
    let explode = ApartSpec::Explode(Explode {
        amount: 1.0,
        by: Units::Parts,
    });
    let mut both = rig();
    both.open("Explode");
    both.found();
    both.server.get().say(layout(1, step));
    both.server.get().say(layout(2, explode));
    both.settle();
    assert!(both.app().stage.is_apart() && clear(&both));

    let mut early = rig();
    early.server.get().say(layout(1, step));
    early.settle();
    early.found();
    assert_eq!(early.app().stage.player.step(), Some(0));
    assert!(clear(&early), "a step that had to be worked out first");
}

/// Pictures of both cards, to look at. They claim nothing.
#[test]
#[ignore = "draws pictures for people"]
fn shots_of_the_cards() {
    for (name, size, touch, theme) in [
        ("desktop_dark", [1280.0, 800.0], false, Theme::Dark),
        ("desktop_light", [1280.0, 800.0], false, Theme::Light),
        ("wide_light", [1700.0, 950.0], false, Theme::Light),
        ("phone_light", [390.0, 760.0], true, Theme::Light),
        ("phone_dark", [360.0, 600.0], true, Theme::Dark),
        ("sideways_light", [844.0, 390.0], true, Theme::Light),
        ("tablet_dark", [820.0, 1100.0], true, Theme::Dark),
    ] {
        let fresh = || {
            let mut server = FakeServer::with(machine(12));
            server.messages = messaging::conversation();
            real(server, size, touch, theme, true)
        };
        let mut rig = fresh();
        shoot(&mut rig, &format!("{name}_0_tools"));
        if rig.h.query_by_label("Explode").is_none() {
            rig.click("Explode or mounting");
            shoot(&mut rig, &format!("{name}_0_tools_menu"));
        }
        rig.open("Explode");
        rig.settle();
        shoot(&mut rig, &format!("{name}_1_explode_waits"));
        rig.found();
        shoot(&mut rig, &format!("{name}_2_explode_checked"));
        rig.click("Groups");
        rig.settle();
        shoot(&mut rig, &format!("{name}_3_explode_groups"));

        let mut rig = fresh();
        rig.open("Mounting");
        shoot(&mut rig, &format!("{name}_4_mounting_waits"));
        rig.found();
        shoot(&mut rig, &format!("{name}_5_mounting_ready"));
        rig.click("Step on");
        rig.settle();
        rig.settle();
        rig.click("Step on");
        shoot(&mut rig, &format!("{name}_6_mounting_step"));

        rig.key(Key::O);
        rig.list();
        shoot(&mut rig, &format!("{name}_a_model_only_list"));
        rig.open("Explode");
        rig.settle();
        shoot(&mut rig, &format!("{name}_b_model_only_explode"));

        let mut rig = fresh();
        rig.open("Mounting");
        let none = no_order(&rig.scene());
        rig.answer(Ok(none));
        shoot(&mut rig, &format!("{name}_7_mounting_none"));
        rig.open("Explode");
        rig.settle();
        shoot(&mut rig, &format!("{name}_8_explode_not_proven"));

        let mut rig = fresh();
        rig.open("Mounting");
        rig.found();
        rig.click("Play");
        rig.server.get().rebuilt(machine(13));
        rig.settle();
        shoot(&mut rig, &format!("{name}_c_rebuilt"));

        let mut rig = fresh();
        rig.open("Explode");
        rig.answer(Err(QueryError::TimeLimit { seconds: 300.0 }));
        shoot(&mut rig, &format!("{name}_9_explode_time_limit"));
    }
}
