//! Measuring whole things: two picks, the estimate at once, the exact number when it comes.

use super::*;
use crate::viewport::{Hit, Marked, Snap};

/// The measuring tool, for whole things.
pub fn things(rig: &mut Rig) {
    rig.key(egui::Key::M);
    rig.click("Things");
}

/// The server answers the last query with something exact.
pub fn answer(rig: &mut Rig) {
    let (request, _, _) = rig.server.get().last_query().expect("a query was asked");
    rig.server.get().say(ServerMsg::Answer {
        request,
        result: Ok(Answer::Measure(Measurement {
            distance: Some(54.0),
            points: Some([[18.0, 40.0, 66.0], [72.0, 40.0, 66.0]]),
            delta: Some([54.0, 0.0, 0.0]),
            angle_deg: Some(0.0),
            axis_distance: Some(60.0),
            ..Default::default()
        })),
    });
    rig.settle();
}

fn query(rig: &Rig) -> (u64, u64, Query) {
    rig.server.get().last_query().expect("a query was asked")
}

#[test]
fn two_bores_give_their_axis_distance_first_as_an_estimate_then_exactly() {
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.must_say("Click a corner, an edge, a face, or a name in the tree.");
    rig.hit("bore_hole", 0, "");
    rig.must_say("Click a second thing for the distance to it.");
    let scene = rig.scene();
    let face = |n| demo::face_of(&scene, demo::node(&scene, "bore_hole", n));
    let a = Target::Face { face: face(0) };
    assert_eq!(query(&rig).2, Query::Measure { a, b: None });

    rig.hit("bore_hole", 2, "");
    let b = Some(Target::Face { face: face(2) });
    let (_, generation, q) = query(&rig);
    assert_eq!((generation, q), (12, Query::Measure { a, b }));
    rig.must_say("60.00 mm");
    rig.must_say("estimate");
    // Measuring is not selecting.
    assert!(rig.selected().is_empty());
    let dims = rig.view.get().look.dimensions.clone();
    assert_eq!(dims.len(), 1);
    assert_eq!(dims[0].text, "60.00 mm");
    let x: Vec<f64> = dims[0].points.iter().map(|p| p[0]).collect();
    assert_eq!(x, [15.0, 75.0]);

    answer(&mut rig);
    rig.must_say("exact");
    assert!(!rig.says("estimate"));
    rig.must_say("54.00 mm");
    // What is beside a number belongs to it: the walls are 54 apart, the axes 60.
    rig.must_say("60.00   0.00   0.00");
    let m = &rig.app().measure;
    let line = m.entries[0].line();
    let told = "Axis distance 60.00 mm, dx 60.00, dy 0.00, dz 0.00, ";
    assert!(line.starts_with(told), "{line}");
    let d = m.context(&rig.scene(), 0).unwrap();
    assert_eq!((d.value, d.delta()), (60.0, Some([60.0, 0.0, 0.0])));
    assert_eq!(d.line, rig.view.get().look.dimensions[0].points);

    // The result stays, with or without the tool, until it is taken away.
    rig.key(egui::Key::Escape);
    assert!(!rig.app().measure.on);
    assert_eq!(rig.view.get().look.dimensions.len(), 1);
    rig.must_say("1 measurement");
    rig.click("Remove all measurements");
    assert!(rig.view.get().look.dimensions.is_empty());
}

/// In the panel on the right while that is open, so that the model stays in sight; else over
/// the view.
#[test]
fn the_numbers_are_seen_with_and_without_the_side_panel() {
    for width in [1280.0, 800.0] {
        let server = FakeServer::with(demo::scene(12));
        let mut rig = Rig::sized(server, [width, 700.0], egui::Theme::Light);
        things(&mut rig);
        rig.hit("bore_hole", 0, "");
        rig.hit("bore_hole", 2, "");
        let number = rig.h.get_by_label("60.00 mm").rect();
        assert_eq!(rig.app().view_rect.contains_rect(number), width < 900.0);
        rig.click("Stop measuring");
        assert!(!rig.app().measure.on);
    }
}

/// Put into the message as an estimate, it gets the exact number when that comes.
#[test]
fn an_attached_measurement_takes_the_exact_answer() {
    let attached = |rig: &Rig| -> Vec<(String, bool)> {
        let all = rig.app().draft.measured.iter().map(|a| &a.context);
        all.map(|d| (d.shown.clone(), d.exact)).collect()
    };
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.hit("plate", 0, "");
    rig.hit("2102_leg", 0, "");
    rig.click("Add to message");
    let estimate = attached(&rig)[0].clone();
    assert!(!estimate.1 && estimate.0 != "54.00 mm", "{estimate:?}");
    let view = rig.app().draft.measured[0].context.view.clone();
    assert!(view.is_some());
    // Pressed again before and after the answer it is still one.
    rig.click("Add to message");
    answer(&mut rig);
    let exact = ("54.00 mm".to_owned(), true);
    assert_eq!(attached(&rig), std::slice::from_ref(&exact));
    rig.click("Add to message");
    assert_eq!(attached(&rig), std::slice::from_ref(&exact));
    assert_eq!(rig.app().draft.measured[0].context.view, view);

    // Another one is another one, also when it begins with the same thing.
    rig.hit("plate", 0, "");
    rig.h
        .get_all_by_label("Add to message")
        .last()
        .unwrap()
        .click();
    rig.settle();
    rig.hit("2102_leg", 1, "");
    answer(&mut rig);
    let both = attached(&rig);
    assert_eq!((both.len(), &both[0]), (2, &exact));
    assert!(both[1].0.ends_with("mm²"), "{both:?}");

    // What was taken from a build that is gone stays as it was.
    rig.type_message("wider");
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    assert_eq!(attached(&rig), both);
    rig.click("Send");
    let server = rig.server.get();
    let sent: Vec<_> = server.sent()[0]
        .measurements
        .iter()
        .map(|d| d.generation)
        .collect();
    assert_eq!(sent, [12, 12]);
}

#[test]
fn a_late_answer_to_the_first_pick_does_not_pass_for_the_pair() {
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.hit("bore_hole", 0, "");
    let (first, _, _) = query(&rig);
    rig.hit("bore_hole", 2, "");
    rig.server.get().say(ServerMsg::Answer {
        request: first,
        result: Ok(Answer::Measure(Measurement {
            diameter: Some(6.0),
            ..Default::default()
        })),
    });
    rig.settle();
    rig.must_say("estimate");
    rig.must_say("60.00 mm");
}

#[test]
fn a_name_in_the_tree_is_a_target_too() {
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.click("M6x20_ISO4762, part");
    rig.must_say("10.00 × 10.00 × 6.00 mm");
    let leg = rig.node("2102_leg", 0);
    rig.hit("2102_leg", 0, "");
    let screw = rig.node("M6x20_ISO4762", 0);
    let Query::Measure { a, b: Some(_) } = query(&rig).2 else {
        panic!("a pair was expected");
    };
    assert_eq!(a, Target::Node { node: screw });
    // From the screw's foot at z = 72 to the top of the leg at z = 60.
    rig.must_say("12.00 mm");
    assert!(rig.selected().is_empty(), "{leg}");
}

// Value: protects=the size of a part is there at once, and its volume, when that takes longer, later or
// with the reason why not; fails_when=the question for the volume is not asked, asked again and again, or
// its failure takes the area away; why_new=no size came in two answers; seam=none; no_claim=how long
// the kernel takes (cli_display.rs)
#[test]
fn a_volume_that_takes_long_comes_after_the_rest() {
    let size = |volume: Option<f64>| Measurement {
        area: Some(800.0),
        volume,
        volume_open: volume.is_none(),
        ..Default::default()
    };
    let late = "it took longer than 300 s";
    for (result, said) in [
        (Ok(Answer::Measure(size(Some(1500.0)))), "1500.00 mm³"),
        (
            Err(QueryError::TimeLimit { seconds: 300.0 }),
            "not known: it took longer than 300 s",
        ),
    ] {
        let mut rig = Rig::ready();
        let say = |rig: &mut Rig, result| {
            let (request, _, _) = query(rig);
            let answer = ServerMsg::Answer { request, result };
            rig.server.get().say(answer);
            rig.settle();
        };
        things(&mut rig);
        rig.click("M6x20_ISO4762, part");
        let node = rig.node("M6x20_ISO4762", 0);
        say(&mut rig, Ok(Answer::Measure(size(None))));
        rig.must_say("800.00 mm²");
        rig.must_say("exact");
        rig.must_say("is being measured");
        assert_eq!(query(&rig).2, Query::Volume { node });

        say(&mut rig, result);
        rig.must_say("800.00 mm²");
        rig.must_say(said);
        assert!(!rig.says("is being measured"));
        // Nothing more is asked.
        assert_eq!(query(&rig).2, Query::Volume { node });
        assert_eq!(rig.says(late), said.contains(late));
    }
}

/// A measured part whose volume the server is still measuring.
fn with_open_volume() -> Rig {
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.click("M6x20_ISO4762, part");
    answer_with(
        &mut rig,
        Measurement {
            area: Some(800.0),
            volume_open: true,
            ..Default::default()
        },
    );
    rig.must_say("is being measured");
    rig
}

/// The server answers the last query with this.
fn answer_with(rig: &mut Rig, m: Measurement) {
    let (request, _, _) = query(rig);
    let result = Ok(Answer::Measure(m));
    rig.server.get().say(ServerMsg::Answer { request, result });
    rig.settle();
}

// Value: protects=a volume that nobody waits for any more is taken back, so that the server, which works
// on one at a time, stops with it: when the measurement is removed, all are cleared, it becomes a
// distance, or another build comes; and nothing else is taken back; fails_when=the server measures on
// for minutes and the volume the user wants next waits for it; why_new=only the mounting search was
// taken back; seam=Measure::say, Long; no_claim=that the server stops (datum-cli serve/tests)
#[test]
fn a_volume_nobody_waits_for_is_taken_back() {
    let ways: [fn(&mut Rig); 5] = [
        |rig| rig.click("Remove this measurement"),
        // (One step back.)
        |rig| rig.key(egui::Key::Escape),
        |rig| {
            rig.hit("bore_hole", 0, "");
            answer(rig);
        },
        |rig| {
            rig.click("Stop measuring");
            rig.click("Remove all measurements");
        },
        |rig| {
            rig.server.get().rebuilt(demo::scene(13));
            rig.settle();
        },
    ];
    for (i, away) in ways.iter().enumerate() {
        let mut rig = with_open_volume();
        let (request, _, asked) = query(&rig);
        assert!(matches!(asked, Query::Volume { .. }), "{asked:?}");
        assert!(rig.cancelled().is_empty());
        away(&mut rig);
        assert_eq!(rig.cancelled(), [request], "way {i}");
        rig.settle();
        assert_eq!(rig.cancelled(), [request], "way {i}: once");
    }
    // What is answered at once is not taken back, nor what has its answer.
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.click("M6x20_ISO4762, part");
    rig.click("Remove this measurement");
    assert!(rig.cancelled().is_empty());
    let mut rig = with_open_volume();
    answer_with(
        &mut rig,
        Measurement {
            volume: Some(1500.0),
            ..Default::default()
        },
    );
    rig.click("Remove this measurement");
    assert!(rig.cancelled().is_empty());
}

// Value: protects=a volume that was being measured when the connection was lost is asked again once it is
// back, with the area still there; fails_when=the page waits for ever for an answer that went to the old
// connection, or takes the old question back on the new one; why_new=only the first question was
// lost before; seam=Measure::forget_asked; no_claim=none
#[test]
fn a_volume_is_asked_again_after_a_lost_connection() {
    let mut rig = with_open_volume();
    let (lost, _, asked) = query(&rig);
    rig.server.get().hang_up();
    for _ in 0..8 {
        rig.settle();
    }
    let (again, _, now) = query(&rig);
    assert!(again > lost, "{again} after {lost}");
    assert_eq!(now, asked);
    assert!(rig.cancelled().is_empty());
    rig.must_say("800.00 mm²");
    rig.must_say("is being measured");
    let volume = Measurement {
        area: Some(800.0),
        volume: Some(1500.0),
        ..Default::default()
    };
    answer_with(&mut rig, volume);
    rig.must_say("1500.00 mm³");
}

// Value: protects=a volume that is known only between two bounds is shown with both; fails_when=one of
// them is shown as the volume, or nothing is; why_new=every other volume here is one number; seam=
// things::rows; no_claim=the bounds (cli_display.rs)
#[test]
fn both_bounds_of_a_volume_are_shown() {
    let mut rig = with_open_volume();
    let between = Measurement {
        area: Some(800.0),
        volume_between: Some([1400.0, 1500.5]),
        ..Default::default()
    };
    answer_with(&mut rig, between);
    rig.must_say("1400.00 to 1500.50 mm³");
    assert!(!rig.says("is being measured"));
}

#[test]
fn a_failed_exact_measurement_keeps_the_estimate_and_says_why() {
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.hit("bore_hole", 0, "");
    rig.hit("plate", 0, "");
    let (request, _, _) = query(&rig);
    rig.server.get().say(ServerMsg::Answer {
        request,
        result: Err(QueryError::Kernel {
            why: "the query process died".into(),
        }),
    });
    rig.settle();
    rig.must_say("No exact value: the query process died");
    rig.must_say("estimate");
}

#[test]
fn a_rebuild_clears_measurements_and_a_new_connection_asks_again() {
    let mut rig = Rig::ready();
    things(&mut rig);
    rig.hit("bore_hole", 0, "");
    let asked = |rig: &Rig| {
        let s = rig.server.get();
        let q = |m: &&ClientMsg| matches!(m, ClientMsg::Query { .. });
        s.heard.iter().filter(q).count()
    };
    assert_eq!(asked(&rig), 1);
    rig.server.get().hang_up();
    for _ in 0..8 {
        rig.settle();
    }
    assert_eq!(asked(&rig), 2);

    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    rig.must_say("The measurements were cleared.");
    assert!(rig.app().measure.on && rig.app().measure.entries.is_empty());
}

#[test]
fn estimates_agree_with_hand_computed_distances() {
    use crate::app::measure::estimate;
    let mut b = demo::Build::default();
    let n = b.node(None, NodeRole::Part, "p", "box");
    let m = b.node(None, NodeRole::Part, "q", "box");
    b.cuboid(n, [0.0; 3], [10.0, 10.0, 10.0]);
    b.cuboid(m, [13.0, 14.0, 2.0], [20.0, 20.0, 8.0]);
    let s = b.scene;
    let (a, c) = (Target::Node { node: n }, Target::Node { node: m });
    // Between the two facing upright edges: 3 and 4 across.
    let e = estimate(&s, a, Some(c)).unwrap();
    assert!((e.distance.unwrap() - 5.0).abs() < 1e-6);
    let d = e.delta.unwrap();
    assert!((d[0] - 3.0).abs() < 1e-6 && (d[1] - 4.0).abs() < 1e-6);
    // Faces 0 and 1 are the two ends across x.
    let e = estimate(&s, Target::Face { face: 0 }, Some(Target::Face { face: 1 })).unwrap();
    assert_eq!(e.plane_distance, Some(10.0));
    assert_eq!(e.angle_deg, Some(0.0));
    // A point above the middle of a face reaches the face, not a corner.
    let e = estimate(
        &s,
        Target::Point {
            at: [5.0, 5.0, 12.5],
        },
        Some(Target::Node { node: n }),
    )
    .unwrap();
    assert!((e.distance.unwrap() - 2.5).abs() < 1e-6);
}

/// The mark of a corner goes along when its part is pulled away, so it has to say whose it is.
#[test]
fn a_measured_corner_is_marked_with_what_it_belongs_to() {
    let mut rig = Rig::ready();
    things(&mut rig);
    let scene = rig.scene();
    let node = demo::node(&scene, "bore_hole", 0);
    let at = [1.0, 2.0, 3.0];
    let hit = Hit {
        face: demo::face_of(&scene, node),
        node,
        point: at,
        snap: Snap::Corner(at),
        cut: false,
    };
    rig.view.click(Some(hit), "");
    rig.settle();
    assert_eq!(
        query(&rig).2,
        Query::Measure {
            a: Target::Point { at },
            b: None
        }
    );
    let marked = rig.view.get().look.selected.clone();
    assert_eq!(marked, [Marked::PointOn { node, at }]);
}
