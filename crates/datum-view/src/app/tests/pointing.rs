//! Measuring from point to point with the real 3D view (without a graphics device, which picking
//! does not need): what is clicked where, and what comes of it.

use datum_view_proto::*;
use egui::{Key, Modifiers, Pos2};
use egui_kittest::kittest::Queryable;
use egui_kittest::Harness;

use super::demo::{self, Build};
use super::fakes::{FakeServer, Server};
use crate::app::geo::{cross, dot, len, sub, unit, V};
use crate::app::link::Link;
use crate::app::measure::{Entry, Run, Trust};
use crate::app::{theme, ViewerApp};
use crate::viewport::{Shape, Viewport};

struct Rig {
    h: Harness<'static, ViewerApp>,
    server: Server,
}

impl Rig {
    fn new(scene: Scene) -> Rig {
        let server = Server::new(FakeServer::with(scene));
        let app = ViewerApp::with(
            Link::new("ws://test/ws".into(), server.dial()),
            Box::new(Viewport::new()),
            Box::new(|ctx| ctx.input(|i| i.time)),
            "tab".into(),
        );
        let h = Harness::builder()
            .with_size([1280.0, 800.0])
            .with_theme(egui::Theme::Dark)
            .with_context_setup(theme::install)
            .build_ui_state(
                |ui, app: &mut ViewerApp| {
                    app.listen(ui.ctx());
                    app.window(ui);
                },
                app,
            );
        let mut rig = Rig { h, server };
        rig.settle();
        rig
    }

    /// Measuring points on the demo machine.
    fn measuring() -> Rig {
        let mut rig = Rig::new(demo::scene(12));
        rig.key(Key::M);
        rig
    }

    /// Until the camera stands still.
    fn settle(&mut self) {
        for _ in 0..4 {
            self.h.step();
        }
        self.h.check_accessibility();
    }

    fn app(&self) -> &ViewerApp {
        self.h.state()
    }

    fn key(&mut self, key: Key) {
        self.h.key_press(key);
        self.settle();
    }

    /// Tab goes through the hook that keeps it from egui.
    fn tab(&mut self) {
        let event = egui::Event::Key {
            key: Key::Tab,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        };
        let mut raw = egui::RawInput {
            events: vec![event],
            ..Default::default()
        };
        self.h.state_mut().take_tab(&mut raw, false);
        assert!(raw.events.is_empty(), "Tab was not used");
        self.settle();
    }

    fn press(&mut self, label: &str) {
        self.h.get_by_label(label).click();
        self.settle();
    }

    fn look(&mut self, from: NamedView) {
        self.h
            .state_mut()
            .act(&egui::Context::default(), crate::app::Action::Look(from));
        // The way there takes a third of a second.
        for _ in 0..40 {
            self.h.step();
        }
    }

    /// Where a point is seen. Only for parallel views.
    fn screen(&self, p: V) -> Pos2 {
        let c = self.app().view.camera().expect("a camera");
        assert!(!c.perspective);
        let rect = self.app().view_rect;
        let back = unit(sub(c.eye, c.target)).unwrap();
        let right = unit(cross(c.up, back)).unwrap();
        let d = sub(p, c.target);
        let k = f64::from(rect.height()) / c.height;
        let (x, y) = (dot(d, right) * k, dot(d, cross(back, right)) * k);
        rect.center() + egui::vec2(x as f32, -y as f32)
    }

    fn point_at(&mut self, p: V) {
        let at = self.screen(p);
        self.h.hover_at(at);
        self.settle();
    }

    fn click(&mut self, p: V) {
        self.click_with(p, Modifiers::NONE);
    }

    fn hold(&mut self, keys: Modifiers) {
        let event = egui::Event::ModifiersChanged(keys);
        self.h.input_mut().events.push(event);
    }

    fn click_with(&mut self, p: V, keys: Modifiers) {
        let at = self.screen(p);
        assert!(
            self.app().view_rect.contains(at),
            "{p:?} is not in the view"
        );
        self.hold(keys);
        self.h.hover_at(at);
        self.h.step();
        for pressed in [true, false] {
            self.h.input_mut().events.push(egui::Event::PointerButton {
                pos: at,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: keys,
            });
            self.h.step();
        }
        // Two clicks in a row are two points, not a double click.
        for _ in 0..30 {
            self.h.step();
        }
        self.hold(Modifiers::NONE);
        self.settle();
    }

    fn runs(&self) -> Vec<&Run> {
        let points = |e: &'_ Entry| matches!(e, Entry::Points(_));
        let all = self.app().measure.entries.iter().filter(|e| points(e));
        all.filter_map(|e| match e {
            Entry::Points(r) => Some(r),
            Entry::Things(_) => None,
        })
        .collect()
    }

    /// The points of the last result.
    fn last(&self) -> Vec<V> {
        self.runs().last().expect("a result").places()
    }

    fn open(&self) -> usize {
        (self.app().measure.open.as_ref()).map_or(0, |r| r.points.len())
    }

    fn says(&self, part: &str) -> bool {
        self.h.query_all_by_label_contains(part).next().is_some()
    }

    #[track_caller]
    fn must_say(&self, part: &str) {
        assert!(self.says(part), "nothing says {part:?}:\n{:#?}", self.h);
    }
}

#[track_caller]
fn same(a: &[V], b: &[V]) {
    let close = a.len() == b.len() && a.iter().zip(b).all(|(p, q)| len(sub(*p, *q)) < 1e-9);
    assert!(close, "{a:?}, not {b:?}");
}

/// Corners of the plate on top: 120 x 80, its upper side at 72.
const FRONT: V = [0.0, 0.0, 72.0];
const RIGHT: V = [120.0, 0.0, 72.0];
const BACK: V = [120.0, 80.0, 72.0];

#[test]
fn two_clicks_give_the_distance_and_the_third_begins_anew() {
    let mut rig = Rig::measuring();
    rig.must_say("Click a point, on the model or beside it.");
    rig.click(FRONT);
    rig.must_say("Click the second point.");
    assert_eq!((rig.open(), rig.runs().len()), (1, 0));
    rig.click(BACK);
    same(&rig.last(), &[FRONT, BACK]);
    // Nothing was asked: both are exact as they are.
    assert!(rig.server.get().last_query().is_none());
    assert_eq!(rig.runs()[0].trust(), Trust::Exact);
    rig.must_say("144.222 mm");
    rig.must_say("exact");
    rig.must_say("120.00   80.00   0.00");
    rig.must_say("33.69° to X   56.31° to Y");
    rig.must_say("corner of plate → corner of plate");
    assert_eq!(rig.app().look.dimensions[0].text, "144.222 mm");

    rig.click(RIGHT);
    assert_eq!((rig.open(), rig.runs().len()), (1, 1));
    rig.click(FRONT);
    same(&rig.last(), &[RIGHT, FRONT]);
    rig.must_say("along X");
    assert_eq!(rig.app().look.dimensions.len(), 2);

    // Each goes away alone.
    rig.h
        .get_all_by_label("Remove this measurement")
        .last()
        .unwrap()
        .click();
    rig.settle();
    same(&rig.last(), &[RIGHT, FRONT]);
    assert_eq!(rig.runs().len(), 1);
}

#[test]
fn a_result_is_copied_as_a_number_or_whole() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.click(BACK);
    let copied = |rig: &mut Rig, button: &str| {
        rig.h.get_by_label(button).click();
        rig.h.step();
        let commands = rig.h.output().platform_output.commands.clone();
        let text = commands.into_iter().find_map(|c| match c {
            egui::OutputCommand::CopyText(t) => Some(t),
            _ => None,
        });
        rig.settle();
        text
    };
    // Four decimals: what is shown is rounded, what is pasted is not.
    assert_eq!(copied(&mut rig, "Copy number").as_deref(), Some("144.2221"));
    let line = "144.222 mm, dx 120.00, dy 80.00, dz 0.00, corner of plate (0.00, 0.00, 72.00) \
                to corner of plate (120.00, 80.00, 72.00)";
    assert_eq!(copied(&mut rig, "Copy all").as_deref(), Some(line));
}

#[test]
fn the_view_can_be_turned_moved_and_zoomed_between_two_clicks() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    let at = rig.screen([60.0, 10.0, 72.0]);
    let before = rig.app().view.camera();
    for (button, by) in [
        (egui::PointerButton::Secondary, [60.0, 20.0]),
        (egui::PointerButton::Middle, [-40.0, 15.0]),
        // With the left button a drag does nothing, above all no point.
        (egui::PointerButton::Primary, [50.0, 30.0]),
    ] {
        let mut pos = at;
        rig.h.hover_at(pos);
        rig.h.step();
        for (pressed, steps) in [(true, 6), (false, 0)] {
            rig.h.input_mut().events.push(egui::Event::PointerButton {
                pos,
                button,
                pressed,
                modifiers: Modifiers::NONE,
            });
            rig.h.step();
            for _ in 0..steps {
                pos += egui::vec2(by[0] / 6.0, by[1] / 6.0);
                rig.h.hover_at(pos);
                rig.h.step();
            }
        }
        assert_eq!((rig.open(), rig.runs().len()), (1, 0), "{button:?}");
    }
    assert_ne!(rig.app().view.camera(), before);
    rig.h.input_mut().events.push(egui::Event::MouseWheel {
        unit: egui::MouseWheelUnit::Line,
        delta: egui::vec2(0.0, -2.0),
        phase: egui::TouchPhase::Move,
        source: egui::MouseWheelSource::Wheel,
        modifiers: Modifiers::NONE,
    });
    for _ in 0..60 {
        rig.h.step();
    }
    rig.click(RIGHT);
    same(&rig.last(), &[FRONT, RIGHT]);
}

#[test]
fn escape_goes_back_step_by_step_and_a_result_stays() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.click(RIGHT);
    // A direction kept, a point dropped, the tool left; the result outlives all of it.
    rig.click(BACK);
    rig.point_at(FRONT);
    rig.tab();
    assert!(rig.app().measure.keep.is_some());
    rig.key(Key::Escape);
    assert!(rig.app().measure.keep.is_none());
    assert_eq!(rig.open(), 1);
    rig.key(Key::Escape);
    assert_eq!(rig.open(), 0);
    assert!(rig.app().measure.on);
    rig.key(Key::Escape);
    assert!(!rig.app().measure.on);
    assert_eq!(rig.app().look.dimensions.len(), 1);
    rig.must_say("1 measurement");
    rig.press("Show");
    assert!(rig.app().measure.on);
    same(&rig.last(), &[FRONT, RIGHT]);
}

#[test]
fn a_path_goes_on_from_the_last_point_and_adds_up() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.click(RIGHT);
    rig.press("Go on");
    assert_eq!((rig.open(), rig.runs().len()), (2, 0));
    rig.click(BACK);
    rig.must_say("200.00 mm");
    rig.must_say("along the path");
    rig.must_say("120.00 + 80.00");
    rig.click([0.0, 80.0, 72.0]);
    rig.key(Key::Enter);
    assert_eq!((rig.open(), rig.runs().len()), (0, 1));
    let run = rig.runs()[0];
    assert_eq!((run.shape, run.value()), (Shape::Path, Some(320.0)));
    assert_eq!(run.numbers().length, Some(320.0));
    // Done with it: the next two clicks are a distance again.
    rig.click(FRONT);
    rig.click(RIGHT);
    assert_eq!(rig.runs()[1].shape, Shape::Line);

    // From the start with the key, and Escape ends it without losing what is there.
    rig.click(FRONT);
    rig.key(Key::C);
    rig.click(RIGHT);
    rig.click(BACK);
    rig.key(Key::Escape);
    assert!(rig.app().measure.on);
    assert_eq!(rig.runs()[2].value(), Some(200.0));
}

#[test]
fn three_points_give_an_angle_at_the_second() {
    let mut rig = Rig::measuring();
    rig.key(Key::A);
    rig.must_say("Click a point on one side of the angle.");
    rig.click(BACK);
    rig.must_say("Click the corner of the angle.");
    rig.click(FRONT);
    rig.click(RIGHT);
    let deg = rig.runs()[0].value().unwrap();
    assert!((deg - (80.0_f64 / 120.0).atan().to_degrees()).abs() < 1e-12);
    rig.must_say("33.69°");
    assert_eq!(rig.app().measure.shape, Shape::Line);
    // One step back takes the corner, not all.
    rig.key(Key::A);
    rig.click(BACK);
    rig.click(FRONT);
    rig.key(Key::Escape);
    assert_eq!((rig.open(), rig.app().measure.shape), (1, Shape::Angle));
}

#[test]
fn shift_and_tab_take_only_the_length_from_the_pointer() {
    let mut rig = Rig::measuring();
    let shift = Modifiers::SHIFT;
    rig.click(FRONT);
    // Near the direction of X, caught by the corner at the back: as far along X as that.
    rig.click_with(RIGHT, shift);
    same(&rig.last(), &[FRONT, RIGHT]);

    // Tab keeps the direction to one corner, the length is that of another.
    rig.click(FRONT);
    rig.point_at(BACK);
    rig.tab();
    let dir = unit(sub(BACK, FRONT)).unwrap();
    rig.click(RIGHT);
    let [a, b] = rig.last()[..] else {
        panic!("two points");
    };
    let far = dot(sub(RIGHT, FRONT), dir);
    same(
        &[a, b],
        &[FRONT, std::array::from_fn(|k| FRONT[k] + far * dir[k])],
    );
    rig.must_say("level with corner of plate");
    // The direction was for this one point.
    assert!(rig.app().measure.keep.is_none());
    // Without a first point Tab is the browser's.
    let scene = rig.app().scene.clone().unwrap();
    assert!(!rig.h.state_mut().measure.keep_direction(&scene));
}

#[test]
fn a_rebuild_takes_the_points_away_and_says_so() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    rig.must_say("The measurements were cleared.");
    assert_eq!(rig.open(), 0);
    assert!(rig.app().measure.on);
    rig.click(FRONT);
    rig.click(RIGHT);
    same(&rig.last(), &[FRONT, RIGHT]);
}

#[test]
fn whole_things_are_one_click_away_and_nothing_is_lost() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.click(RIGHT);
    rig.press("Things");
    assert!(rig.app().look.pointing.is_none());
    rig.click([15.0, 43.0, 72.0]);
    let asked = rig.server.get().last_query();
    assert!(matches!(asked, Some((_, 12, Query::Measure { .. }))));
    rig.press("Points");
    rig.click(BACK);
    rig.click(RIGHT);
    assert_eq!(rig.app().measure.entries.len(), 3);
    assert_eq!(rig.runs().len(), 2);
}

#[test]
fn snaps_are_switched_off_one_by_one() {
    let mut rig = Rig::measuring();
    let mid = [60.0, 0.0, 72.0];
    rig.click(mid);
    rig.press("Snap to middles");
    rig.press("Snap to edges");
    rig.click([60.5, 1.0, 72.0]);
    let last = rig.last();
    same(&last[..1], &[mid]);
    assert!((last[1][0] - 60.5).abs() < 1e-3 && (last[1][1] - 1.0).abs() < 1e-3);
    rig.must_say("flat face of plate");
}

// ---- the kernel's answers ------------------------------------------------------------------

/// A block whose front upper edge is a spline: the mesh runs 0.04 mm below the true curve.
fn with_spline() -> Scene {
    let mut b = Build::default();
    let part = b.node(None, NodeRole::Part, "block", "loft");
    b.cuboid(part, [0.0, 0.0, 0.0], [60.0, 40.0, 10.0]);
    let name = "b-spline".to_owned();
    for e in &mut b.scene.edges {
        let ends = &b.scene.mesh.edge_points[e.points as usize..][..2];
        if ends.iter().all(|p| p[1] == 0.0 && p[2] == 10.0) {
            e.curve = Curve::Other { name: name.clone() };
        }
    }
    b.scene.generation = 3;
    b.scene.title = "block.datum".into();
    b.scene
}

impl Rig {
    /// The last question about a point, answered.
    fn answer_point(&mut self, at: V) -> PointOn {
        let (request, _, query) = self.server.get().last_query().expect("a question");
        let Query::Point(on) = query else {
            panic!("{query:?}");
        };
        self.server.get().say(ServerMsg::Answer {
            request,
            result: Ok(Answer::Point { at }),
        });
        self.settle();
        on
    }
}

#[test]
fn a_point_on_a_spline_is_an_estimate_until_the_kernel_answers() {
    let mut rig = Rig::new(with_spline());
    rig.key(Key::M);
    let corner = [60.0, 40.0, 10.0];
    rig.click(corner);
    rig.click([30.0, 0.0, 10.0]);
    rig.must_say("estimate");
    assert_eq!(rig.runs()[0].trust(), Trust::Estimate);
    let on = rig.answer_point([30.1, 0.0, 10.04]);
    assert_eq!(on.rule, PointRule::Middle);
    assert!(matches!(on.on, Target::Edge { .. }));
    same(&rig.last(), &[corner, [30.1, 0.0, 10.04]]);
    rig.must_say("exact");

    // Whatever follows from the point follows its exact place: the foot of a perpendicular
    // onto the far side, and a point kept to an axis.
    rig.click([30.0, 0.0, 10.0]);
    rig.click_with([30.0, 40.0, 10.0], Modifiers::SHIFT);
    rig.answer_point([30.1, 0.0, 10.04]);
    same(&rig.last(), &[[30.1, 0.0, 10.04], [30.1, 40.0, 10.04]]);
    assert_eq!(rig.runs()[1].trust(), Trust::Exact);
}

#[test]
fn a_kernel_that_cannot_tell_leaves_the_estimate_and_the_reason() {
    let mut rig = Rig::new(with_spline());
    rig.key(Key::M);
    rig.click([30.0, 0.0, 10.0]);
    rig.click([60.0, 40.0, 10.0]);
    // The connection breaks before the answer: the new one is asked again.
    let before = rig.server.get().last_query().unwrap();
    rig.server.get().hang_up();
    for _ in 0..40 {
        rig.settle();
    }
    let after = rig.server.get().last_query().unwrap();
    assert_ne!(before.0, after.0);
    assert_eq!(before.2, after.2);
    rig.server.get().say(ServerMsg::Answer {
        request: after.0,
        result: Err(QueryError::Kernel {
            why: "the query process died".into(),
        }),
    });
    rig.settle();
    rig.must_say("No exact value: the query process died.");
    rig.must_say("50.00 mm");
}

// ---- empty space ---------------------------------------------------------------------------

#[test]
fn a_distance_in_empty_space_lies_on_the_grid_that_is_shown() {
    let mut rig = Rig::measuring();
    let grid = |rig: &Rig| rig.app().look.grid.clone().expect("a grid");
    assert_eq!(grid(&rig).name, "Top");
    let (a, b) = ([60.0, -30.0, 0.0], [70.0, -20.0, 0.0]);
    rig.click(a);
    rig.click(b);
    let close = |p: &V, q: &V| len(sub(*p, *q)) < 1e-3;
    assert!(rig.last().iter().zip([a, b]).all(|(p, q)| close(p, &q)));
    assert!(rig.last().iter().all(|p| p[2] == 0.0));
    rig.must_say("by eye");
    rig.must_say("free space → free space");

    // With the grid as a snap the points are on its crossings, and that is no guess.
    rig.press("Snap to the grid");
    rig.click([60.3, -29.6, 0.0]);
    rig.click([69.6, -20.2, 0.0]);
    same(&rig.last(), &[a, b]);
    assert_eq!(rig.runs()[1].trust(), Trust::Exact);

    // Out of the tool the grid goes, unless the user keeps it.
    rig.key(Key::Escape);
    assert!(rig.app().look.grid.is_none());
    rig.h.state_mut().measure.board.always = true;
    rig.settle();
    assert!(rig.app().look.grid.is_some());
}

#[test]
fn one_point_on_the_model_and_one_in_space() {
    let mut rig = Rig::measuring();
    rig.press("Snap to the grid");
    rig.click(FRONT);
    rig.click([60.0, -30.0, 0.0]);
    same(&rig.last(), &[FRONT, [60.0, -30.0, 0.0]]);
    let m = &rig.app().measure;
    let d = m.context(&rig.app().scene.clone().unwrap(), 0).unwrap();
    assert_eq!(d.kind, MeasureKind::Distance);
    assert!(d.exact);
    assert_eq!(
        d.ends[0].on.as_ref().unwrap().path.last().unwrap().name,
        "plate"
    );
    assert!(d.ends[0].plane.is_none() && d.ends[1].on.is_none());
    let plane = d.ends[1].plane.as_ref().unwrap();
    assert_eq!((plane.name.as_str(), plane.height), ("Top", 0.0));
}

#[test]
fn the_automatic_plane_follows_the_view_but_not_during_a_measurement() {
    let mut rig = Rig::measuring();
    let name = |rig: &Rig| rig.app().look.grid.as_ref().unwrap().name.clone();
    rig.look(NamedView::Front);
    assert_eq!(name(&rig), "Front");
    rig.press("Snap to the grid");
    rig.click([30.0, 0.0, 20.0]);
    rig.look(NamedView::Iso);
    rig.look(NamedView::Right);
    // From here the plane is seen edge on. It stays, and says what to do.
    assert_eq!(name(&rig), "Front");
    rig.look(NamedView::Iso);
    rig.click([30.0, 0.0, 50.0]);
    same(&rig.last(), &[[30.0, 0.0, 20.0], [30.0, 0.0, 50.0]]);
    rig.look(NamedView::Right);
    assert_eq!(name(&rig), "Right");

    // One that was chosen stays, until the user looks from a standard side.
    rig.h
        .state_mut()
        .measure
        .board
        .choose(crate::app::measure::board::Choice::View(NamedView::Top));
    rig.look(NamedView::Iso);
    assert_eq!(name(&rig), "Top");
    rig.look(NamedView::Left);
    assert_eq!(name(&rig), "Left");
}

#[test]
fn the_grid_is_put_through_a_point_or_on_a_face() {
    use crate::app::measure::board::Ask;
    let mut rig = Rig::measuring();
    rig.press("Snap to the grid");
    let ask = |rig: &mut Rig, what| {
        rig.h.state_mut().measure.board.ask = Some(what);
        rig.settle();
    };
    ask(&mut rig, Ask::Point);
    rig.must_say("Click the point the grid is to go through.");
    rig.click(FRONT);
    // That click measured nothing, and now empty space is at the height of the plate.
    assert_eq!((rig.open(), rig.runs().len()), (0, 0));
    let name = |rig: &Rig| rig.app().look.grid.as_ref().unwrap().name.clone();
    assert_eq!(name(&rig), "Top at z 72.00");
    rig.click([-20.0, 10.0, 72.0]);
    rig.click(FRONT);
    same(&rig.last(), &[[-20.0, 10.0, 72.0], FRONT]);

    ask(&mut rig, Ask::Face);
    rig.click([15.0, 35.0, 78.0 - 2.0]);
    rig.must_say("That face is not flat. Click a flat one.");
    let front = [50.0, 0.0, 65.0];
    rig.click(front);
    let plane = rig.app().look.grid.as_ref().unwrap().plane;
    assert_eq!(plane.normal(), [0.0, -1.0, 0.0]);
    // It begins at the nearest corner, not just anywhere.
    assert_eq!(plane.origin, [0.0, 0.0, 60.0]);
    // Back where it was.
    rig.h.state_mut().measure.board.home();
    rig.settle();
    assert_eq!(name(&rig), "Top");
}

/// The demo machine with its plate `by` thicker.
fn thicker(generation: u64, by: f64) -> Scene {
    let mut s = demo::scene(generation);
    let up = |p: &mut V| p[2] += if p[2] == 72.0 { by } else { 0.0 };
    let m = &mut s.mesh;
    for p in m.positions.iter_mut().chain(&mut m.edge_points) {
        let mut q = p.map(f64::from);
        up(&mut q);
        *p = q.map(|x| x as f32);
    }
    m.edge_ends.iter_mut().flatten().for_each(up);
    for f in &mut s.faces {
        if let Surface::Plane { origin, .. } = &mut f.surface {
            up(origin);
        }
    }
    for e in &mut s.edges {
        if let Curve::Circle { center, .. } = &mut e.curve {
            up(center);
        }
    }
    s
}

/// After a rebuild the grid is where the face is, or the corner it was put through, and the agent
/// is told that place.
#[test]
fn a_grid_moves_with_what_it_was_put_on() {
    use crate::app::measure::board::Ask;
    for (ask, at, name, now) in [
        (Ask::Face, [60.0, 70.0, 72.0], "On a face", "On a face"),
        (Ask::Point, BACK, "Top at z 72.00", "Top at z 87.00"),
        (
            Ask::Point,
            [45.0, 40.0, 72.0],
            "Top at z 72.00",
            "Top at z 87.00",
        ),
        (
            Ask::Point,
            [60.0, 70.0, 72.0],
            "Top at z 72.00",
            "Top at z 87.00",
        ),
    ] {
        let mut rig = Rig::measuring();
        rig.press("Snap to the grid");
        rig.h.state_mut().measure.board.ask = Some(ask);
        rig.settle();
        rig.click(at);
        let grid = |rig: &Rig| rig.app().look.grid.clone().expect("a grid");
        assert_eq!(grid(&rig).name, name);
        let before = grid(&rig).plane.origin;
        // By more than the plate was thick: the corner nearest to the old one is another now.
        rig.server.get().rebuilt(thicker(13, 15.0));
        rig.settle();
        let after = grid(&rig);
        assert_eq!(after.name, now);
        assert_eq!(after.plane.origin, [before[0], before[1], 87.0], "{at:?}");
        rig.click([-20.0, 10.0, 87.0]);
        rig.click([0.0, 0.0, 87.0]);
        let scene = rig.app().scene.clone().unwrap();
        let d = rig.app().measure.context(&scene, 0).unwrap();
        let plane = d.ends[0].plane.as_ref().unwrap();
        assert_eq!((plane.name.as_str(), plane.origin[2]), (now, 87.0));

        // The step that made it is gone. The grid stays, and says where that is.
        let mut other = thicker(14, 15.0);
        for n in &mut other.nodes {
            n.name = format!("new {}", n.name);
        }
        rig.server.get().rebuilt(other);
        rig.settle();
        assert_eq!(grid(&rig).name, "Top at z 87.00");
        assert_eq!(grid(&rig).plane, after.plane);
    }
}

/// Up from the plane: the key and a click say where, the next click how high.
#[test]
fn a_point_is_lifted_off_the_plane() {
    let mut rig = Rig::measuring();
    rig.press("Snap to the grid");
    rig.click(FRONT);
    let foot = [60.0, -30.0, 0.0];
    rig.click_with(foot, Modifiers::COMMAND);
    rig.must_say("Move straight up or down and click the height.");
    assert_eq!(rig.open(), 1);
    rig.click([60.0, -30.0, 30.0]);
    same(&rig.last(), &[FRONT, [60.0, -30.0, 30.0]]);
    let scene = rig.app().scene.clone().unwrap();
    let d = rig.app().measure.context(&scene, 0).unwrap();
    assert_eq!(d.ends[1].plane.as_ref().unwrap().height, 30.0);

    // As high as something on the model.
    rig.click_with(foot, Modifiers::COMMAND);
    rig.click(FRONT);
    rig.click(FRONT);
    same(&rig.last(), &[[60.0, -30.0, 72.0], FRONT]);
    // One step back drops the foot, not more.
    rig.click_with(foot, Modifiers::COMMAND);
    rig.key(Key::Escape);
    assert!(rig.app().measure.lift.is_none() && rig.app().measure.on);
}

// ---- what the word "exact" needs ------------------------------------------------------------

/// The distance between two places is always worked out exactly. But "exact" it is called only when
/// the geometry gave both, and everything they were found with.
#[test]
fn a_place_chosen_by_eye_is_never_called_exact() {
    let mut rig = Rig::measuring();
    let (up, shift) = (Modifiers::COMMAND, Modifiers::SHIFT);
    let space = [60.0, -30.0, 0.0];
    let trust = |rig: &Rig| rig.runs().last().unwrap().trust();
    // Over a place in empty space as high as a corner.
    rig.click(FRONT);
    rig.click_with(space, up);
    rig.click(BACK);
    assert_eq!(rig.last()[1][2], 72.0);
    assert_eq!(trust(&rig), Trust::ByEye);
    rig.must_say("by eye");
    // As far as a corner, in a direction that was pointed at.
    rig.click(FRONT);
    rig.point_at(space);
    rig.tab();
    rig.click(BACK);
    assert_eq!(trust(&rig), Trust::ByEye);
    // Anywhere on an edge, and on a face.
    for p in [[45.0, 0.0, 72.0], [60.0, 70.0, 72.0]] {
        rig.click(FRONT);
        rig.click(p);
        assert_eq!(trust(&rig), Trust::ByEye, "{p:?}");
    }
    let line = rig.runs().last().unwrap().line();
    assert!(line.ends_with("(by eye)"), "{line}");

    // All of an edge that runs across the line is as far along it: no matter where one points.
    rig.click(FRONT);
    rig.click_with([120.0, 33.0, 72.0], shift);
    same(&rig.last(), &[FRONT, RIGHT]);
    assert_eq!(trust(&rig), Trust::Exact);
    // But not of one that runs along it.
    rig.click(BACK);
    rig.click_with([45.0, 80.0, 72.0], shift);
    assert_eq!(trust(&rig), Trust::ByEye);

    // The crossings of the grid are as good as the place the grid was put through.
    rig.press("Snap to the grid");
    rig.click(FRONT);
    rig.click_with(space, up);
    rig.click(BACK);
    assert_eq!(trust(&rig), Trust::Exact);
    for (through, wanted) in [(FRONT, Trust::Exact), ([60.0, 70.0, 72.0], Trust::ByEye)] {
        rig.h.state_mut().measure.board.ask = Some(crate::app::measure::board::Ask::Point);
        rig.settle();
        rig.click(through);
        rig.click(FRONT);
        rig.click([-20.0, 10.0, 72.0]);
        assert_eq!(trust(&rig), wanted, "{through:?}");
    }
}

/// So is one on a cut that was put there by hand: its grid, and where it goes through an edge.
#[test]
fn a_place_on_a_cut_is_as_good_as_the_cut() {
    use crate::app::measure::board::Choice;
    use crate::app::section::Section;
    use crate::viewport::{Pull, PullStep};
    type Put = fn(&mut Section);
    let put: [(&str, Put, Trust); 4] = [
        (
            "arrow",
            |s| {
                s.pull(Some(Pull {
                    offset: 50.3,
                    step: PullStep::LetGo,
                }));
            },
            Trust::ByEye,
        ),
        ("slider", |s| s.move_to(50.3, true), Trust::ByEye),
        ("typed", |s| s.move_to(50.3, false), Trust::Exact),
        (
            "typed after the slider",
            |s| {
                s.move_to(40.0, true);
                s.move_to(50.3, false);
            },
            Trust::Exact,
        ),
    ];
    for (how, put, wanted) in put {
        let mut rig = Rig::new(demo::scene(12));
        rig.key(Key::S);
        // Of which half is taken away nothing depends here.
        put(&mut rig.h.state_mut().section);
        rig.settle();
        assert_eq!(
            rig.app().section.plane().map(|p| p.offset.abs()),
            Some(50.3)
        );
        rig.key(Key::M);
        let trust = |rig: &Rig| rig.runs().last().unwrap().trust();
        // Through the upper front edge of the plate.
        let corner = match rig.app().section.flipped {
            true => RIGHT,
            false => FRONT,
        };
        rig.click(corner);
        rig.click([50.3, 0.0, 72.0]);
        same(&rig.last(), &[corner, [50.3, 0.0, 72.0]]);
        assert_eq!(trust(&rig), wanted, "edge, {how}");

        rig.press("Snap to the grid");
        rig.h.state_mut().measure.board.choose(Choice::Cut);
        rig.settle();
        rig.click(corner);
        rig.click([50.3, -30.0, 0.0]);
        same(&rig.last(), &[corner, [50.3, -30.0, 0.0]]);
        assert_eq!(trust(&rig), wanted, "grid, {how}");
        // Where nothing comes from the cut it does not matter.
        rig.h.state_mut().measure.board.home();
        rig.settle();
        rig.click(corner);
        rig.click([corner[0], 0.0, 60.0]);
        assert_eq!(trust(&rig), Trust::Exact, "corner, {how}");
    }
}

/// Where a line comes from a place that only the kernel knows, it has to be asked for that too.
#[test]
fn a_line_from_a_spline_waits_for_the_kernel() {
    let mut rig = Rig::new(with_spline());
    rig.key(Key::M);
    let (middle, true_middle) = ([30.0, 0.0, 10.0], [30.1, 0.0, 10.04]);
    // Straight up from the middle of the spline, as high as a corner.
    rig.click([60.0, 40.0, 10.0]);
    rig.click_with(middle, Modifiers::COMMAND);
    rig.click([60.0, 0.0, 0.0]);
    assert_eq!(rig.runs()[0].trust(), Trust::Estimate);
    let on = rig.answer_point(true_middle);
    assert_eq!(on.rule, PointRule::Middle);
    same(&rig.last(), &[[60.0, 40.0, 10.0], [30.1, 0.0, 0.0]]);
    assert_eq!(rig.runs()[0].trust(), Trust::Exact);

    // Towards it, as far as a corner.
    let start = [60.0, 0.0, 0.0];
    rig.click(start);
    rig.point_at(middle);
    rig.tab();
    rig.click([0.0, 0.0, 10.0]);
    assert_eq!(rig.runs()[1].trust(), Trust::Estimate);
    rig.answer_point(true_middle);
    let dir = unit(sub(true_middle, start)).unwrap();
    let far = dot(sub([0.0, 0.0, 10.0], start), dir);
    same(
        &rig.last(),
        &[start, std::array::from_fn(|k| start[k] + far * dir[k])],
    );
    assert_eq!(rig.runs()[1].trust(), Trust::Exact);
}

/// The answer about the first point comes while the direction to a foot of a perpendicular from it
/// is kept already, or a height is being set over one: the foot moves with it.
#[test]
fn a_kept_direction_follows_the_point_it_comes_from() {
    let (middle, true_middle) = ([30.0, 0.0, 10.0], [30.1, 0.0, 10.04]);
    for lifted in [false, true] {
        let mut rig = Rig::new(with_spline());
        rig.key(Key::M);
        rig.click(middle);
        // The middle of the far edge is in the same place, and stays there.
        let snaps = &mut rig.h.state_mut().measure.snaps;
        *snaps = snaps.with(SnapKind::Mid, false);
        let foot = [30.0, 40.0, 10.0];
        if lifted {
            rig.click_with(foot, Modifiers::COMMAND);
        } else {
            rig.point_at(foot);
            rig.tab();
        }
        rig.answer_point(true_middle);
        rig.click([60.0, 0.0, 0.0]);
        let wanted = if lifted {
            [30.1, 40.0, 0.0]
        } else {
            let dir = unit(sub([30.1, 40.0, 10.0], true_middle)).unwrap();
            let far = dot(sub([60.0, 0.0, 0.0], true_middle), dir);
            std::array::from_fn(|k| true_middle[k] + far * dir[k])
        };
        same(&rig.last(), &[true_middle, wanted]);
        assert_eq!(rig.runs()[0].trust(), Trust::Exact);
    }
}

// ---- for the agent -------------------------------------------------------------------------

/// A point kept on a line is not where the thing is that says how far along.
#[test]
fn a_point_level_with_a_corner_is_not_said_to_be_the_corner() {
    let mut rig = Rig::measuring();
    rig.press("Snap to the grid");
    let end = |rig: &Rig| {
        let scene = rig.app().scene.clone().unwrap();
        let m = &rig.app().measure;
        let d = m.context(&scene, m.entries.len() - 1).unwrap();
        (d.exact, d.ends[1].clone())
    };
    rig.click(FRONT);
    rig.click_with([60.0, -30.0, 0.0], Modifiers::COMMAND);
    rig.click(BACK);
    same(&rig.last(), &[FRONT, [60.0, -30.0, 72.0]]);
    let (exact, e) = end(&rig);
    assert!(exact);
    assert_eq!(e.name, "level with corner of plate, in free space");
    assert_eq!((e.snap, &e.on, &e.plane), (None, &None, &None));
    assert_eq!(e.at, Some([60.0, -30.0, 72.0]));
    // Where the line goes right through the corner it is the corner.
    rig.click(FRONT);
    rig.click_with(RIGHT, Modifiers::SHIFT);
    let (_, e) = end(&rig);
    assert_eq!(e.name, "corner of plate");
    assert!(e.on.is_some() && e.snap == Some(SnapKind::End));
}

#[test]
fn a_measurement_goes_along_with_a_message_only_when_asked_to() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.click(BACK);
    let write = |rig: &mut Rig, text: &str| {
        rig.h.get_by_label("Message to the agent").focus();
        rig.h.step();
        rig.h.get_by_label("Message to the agent").type_text(text);
        rig.settle();
    };
    write(&mut rig, "longer");
    rig.press("Send");
    assert!(rig.server.get().sent()[0].measurements.is_empty());

    rig.press("Add to message");
    rig.press("Add to message");
    // A chip, that can be taken away, and outlives a rebuild with the words.
    rig.h.get_by_label("Remove 144.222 mm from the message");
    write(&mut rig, "make this 150 mm");
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    rig.must_say("build 12");
    rig.press("Send");
    let server = rig.server.get();
    let sent = server.sent()[1].clone();
    // The server kept the build while the user was writing, or nobody could draw it any more.
    let told = server.heard.iter().filter_map(|m| match m {
        ClientMsg::RefersTo { builds } => Some(builds.clone()),
        _ => None,
    });
    assert_eq!(told.collect::<Vec<_>>()[..2], [vec![12], vec![12, 13]]);
    drop(server);
    assert_eq!(sent.measurements.len(), 1);
    let d = &sent.measurements[0];
    assert_eq!((d.generation, d.shown.as_str()), (12, "144.222 mm"));
    assert!((d.value - 14400.0_f64.hypot(0.0).sqrt().hypot(80.0)).abs() < 1e-9);
    assert_eq!(d.numbers.delta, Some([120.0, 80.0, 0.0]));
    assert_eq!(d.view.as_ref().map(|v| v.generation), Some(12));
    let on = d.ends[1].on.as_ref().unwrap();
    assert_eq!(on.path.last().unwrap().source.as_ref().unwrap().line, 28);
    assert!(!rig.says("Remove 144.222 mm from the message"));
}

/// A result is marked in the view by pointing at it, there or in the list.
#[test]
fn the_number_in_the_view_marks_its_result() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.click(RIGHT);
    let marked = |rig: &Rig| rig.app().look.dimensions[0].marked;
    assert!(!marked(&rig));
    rig.point_at([60.0, 0.0, 72.0]);
    assert!(marked(&rig));
    // A click on it keeps it marked and is no point.
    rig.click([60.0, 0.0, 72.0]);
    assert_eq!(rig.open(), 0);
    rig.point_at([60.0, 70.0, 72.0]);
    assert!(marked(&rig));
    // The same from the list: a click on its number there lets go of it again.
    let number = rig.h.get_all_by_label("120.00 mm").last().unwrap().rect();
    rig.h.hover_at(number.center());
    rig.settle();
    assert_eq!(rig.app().measure.hovered, Some(0));
    for pressed in [true, false] {
        rig.h.input_mut().events.push(egui::Event::PointerButton {
            pos: number.center(),
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        });
        rig.h.step();
    }
    assert_eq!(rig.app().measure.selected, None);
    // Once something is begun the number is in nobody's way.
    rig.click([60.0, 70.0, 72.0]);
    rig.click([60.0, 0.0, 72.0]);
    assert_eq!(rig.runs().len(), 2);
}

// ---- over the model ------------------------------------------------------------------------

impl Rig {
    fn sized(size: [f32; 2], only: bool) -> Rig {
        let mut rig = Rig::new(demo::scene(12));
        rig.h.set_size(size.into());
        rig.settle();
        if only {
            rig.key(Key::O);
        }
        rig.wait(1.0);
        rig.key(Key::M);
        rig
    }

    fn wait(&mut self, seconds: f64) {
        let until = self.app().now + seconds;
        while self.app().now < until {
            self.h.step();
        }
    }
}

/// All of the card is in the window with every setting open and more results than it has room
/// for, and the last line can be reached.
#[test]
fn the_card_over_the_model_is_never_cut_off() {
    for (size, only) in [
        ([1024.0, 700.0], true),
        ([1024.0, 700.0], false),
        ([700.0, 560.0], false),
        ([1280.0, 800.0], true),
    ] {
        let mut rig = Rig::sized(size, only);
        if !only && size[0] > 900.0 {
            rig.key(Key::D);
        }
        rig.press("Snaps and grid");
        rig.wait(0.5);
        let view = rig.app().view_rect;
        for label in ["Stop measuring", "Snap to the grid", "Place ▾"] {
            let at = rig.h.get_by_label(label).rect();
            assert!(view.contains_rect(at), "{size:?} {only}: {label} {at}");
        }
        rig.press("Snaps and grid");
        // Where the card is not.
        for _ in 0..6 {
            rig.click(BACK);
            rig.click(RIGHT);
        }
        rig.wait(0.5);
        // The newest is on top; below it there is more to scroll to.
        let newest = rig.h.get_by_label("Measurement 6").rect();
        let copy = rig.h.get_by_label("Copy all").rect();
        assert!(view.contains_rect(copy), "{size:?} {only}: {copy}");
        assert!(
            newest.top() > view.top() + 48.0,
            "{size:?} {only}: {newest}"
        );
    }
}

/// Over the model the panels slide in when the pointer rests at an edge. Not while it is on its
/// way to the second point: there may be something to measure there.
#[test]
fn the_edges_stay_quiet_while_a_point_is_placed() {
    let mut rig = Rig::sized([1280.0, 800.0], true);
    rig.click(FRONT);
    let edge = rig.app().view_rect.right_center() + egui::vec2(-5.0, 80.0);
    rig.h.hover_at(edge);
    rig.wait(1.5);
    assert!(!rig.app().right.is_out());
    rig.click(RIGHT);
    same(&rig.last(), &[FRONT, RIGHT]);
    rig.h.hover_at(edge);
    rig.wait(1.5);
    assert!(rig.app().right.is_out());
}

#[test]
fn backspace_goes_back_as_escape_does() {
    let mut rig = Rig::measuring();
    rig.click(FRONT);
    rig.key(Key::Backspace);
    assert_eq!(rig.open(), 0);
    assert!(rig.app().measure.on);
    rig.key(Key::Backspace);
    assert!(!rig.app().measure.on);
}

#[test]
fn a_double_click_is_one_point() {
    let mut rig = Rig::measuring();
    let quick = |rig: &mut Rig, p: V| {
        let at = rig.screen(p);
        rig.h.hover_at(at);
        rig.h.step();
        // A step of the harness is a quarter of a second, too long between two such clicks.
        for _ in 0..2 {
            for pressed in [true, false] {
                rig.h.input_mut().events.push(egui::Event::PointerButton {
                    pos: at,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Modifiers::NONE,
                });
            }
            rig.h.step();
        }
        rig.wait(1.0);
    };
    quick(&mut rig, FRONT);
    assert_eq!((rig.open(), rig.runs().len()), (1, 0));
    quick(&mut rig, RIGHT);
    assert_eq!((rig.open(), rig.runs().len()), (0, 1));
}

/// A name in the tree is no point.
#[test]
fn the_tree_selects_while_points_are_measured() {
    let mut rig = Rig::measuring();
    rig.press("M6x20_ISO4762, part");
    assert!(rig.app().measure.entries.is_empty());
    assert_eq!(rig.app().selection.picks.len(), 1);
}
