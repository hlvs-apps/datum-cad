//! What the pointer does to the 3D view. No graphics device is needed for that.

#[path = "../examples/viewport/demo.rs"]
mod demo;

use std::sync::Arc;

use datum_view::buttons::Buttons;
use datum_view::scroll::Scrolling;
use datum_view::viewport::plane::Plane;
use datum_view::viewport::snap::{Aim, Snaps};
use datum_view::viewport::{
    Covered, CutArrow, EarlyBodies, Look, Marked, Pointing, Pull, PullStep, Reading, Snap,
    Viewport, ViewportOutput,
};
use datum_view_proto::{Camera, NamedView, Scene, SectionPlane};
use egui::{pos2, vec2, Event, Modifiers, PointerButton, Pos2};

const SIZE: [f32; 2] = [800.0, 600.0];
const MIDDLE: Pos2 = pos2(400.0, 300.0);

struct Window {
    ctx: egui::Context,
    view: Viewport,
    look: Look,
    time: f64,
    repaint: bool,
    /// The last one that was not the usual arrow.
    cursor: egui::CursorIcon,
    size: [f32; 2],
    /// So much of the window's lower end is taken by something else, and of its left side.
    below: f32,
    beside: f32,
    /// Pixels per point.
    ratio: f32,
}

impl Window {
    fn new() -> Window {
        Window {
            ctx: egui::Context::default(),
            view: Viewport::new(),
            look: Look::default(),
            time: 0.0,
            repaint: false,
            cursor: egui::CursorIcon::Default,
            size: SIZE,
            below: 0.0,
            beside: 0.0,
            ratio: 1.0,
        }
    }

    /// A 40 mm cube on the origin, seen from the front, at rest.
    fn with_cube() -> Window {
        let mut w = Window::new();
        w.view.set_scene(Arc::new(cube(40.0)));
        w.view.look_from(NamedView::Front, &[], &Look::default());
        w.settle();
        w
    }

    fn frame(&mut self, events: Vec<Event>) -> ViewportOutput {
        self.time += 0.02;
        let mut input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, self.size.into())),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        (input.viewports.entry(egui::ViewportId::ROOT).or_default()).native_pixels_per_point =
            Some(self.ratio);
        let mut out = ViewportOutput::default();
        let mut full = self.ctx.run_ui(input, |ui| {
            let mut rect = ui.max_rect();
            rect.max.y -= self.below;
            rect.min.x += self.beside;
            ui.scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
                out = self.view.ui(ui, &self.look);
            });
        });
        full.textures_delta.clear();
        if full.platform_output.cursor_icon != egui::CursorIcon::Default {
            self.cursor = full.platform_output.cursor_icon;
        }
        self.repaint = full
            .viewport_output
            .values()
            .any(|v| v.repaint_delay.is_zero());
        out
    }

    /// A frame in the browser, which says what is pressed.
    fn page(&mut self, buttons: &mut Buttons, mut events: Vec<Event>) -> ViewportOutput {
        buttons.complete(&self.ctx, &mut events);
        self.frame(events)
    }

    fn settle(&mut self) -> ViewportOutput {
        let mut out = self.frame(vec![]);
        for _ in 0..200 {
            if !self.repaint {
                return out;
            }
            out = self.frame(vec![]);
        }
        panic!("the view never comes to rest");
    }

    fn camera(&self) -> Camera {
        self.view.camera().expect("a scene was framed")
    }

    /// Press at `from`, move by `by` in steps, release.
    fn drag(&mut self, button: PointerButton, from: Pos2, by: egui::Vec2) -> ViewportOutput {
        self.frame(vec![Event::PointerMoved(from)]);
        self.frame(vec![press(from, button, true)]);
        let mut moved = false;
        // Slowly at first: egui calls it a drag only after some points.
        for part in [0.02, 0.04, 0.3, 0.6, 1.0] {
            let p = from + by * part;
            let out = self.frame(vec![Event::PointerMoved(p)]);
            moved |= out.camera_moved;
            assert!(
                out.hover.is_none() || part < 0.1,
                "nothing is hovered during a drag"
            );
        }
        let mut out = self.frame(vec![press(from + by, button, false)]);
        out.camera_moved |= moved;
        out
    }

    fn click(&mut self, at: Pos2) -> ViewportOutput {
        self.frame(vec![Event::PointerMoved(at)]);
        self.frame(vec![press(at, PointerButton::Primary, true)]);
        self.frame(vec![press(at, PointerButton::Primary, false)])
    }
}

fn press(pos: Pos2, button: PointerButton, pressed: bool) -> Event {
    Event::PointerButton {
        pos,
        button,
        pressed,
        modifiers: Modifiers::NONE,
    }
}

fn wheel(delta: egui::Vec2, modifiers: Modifiers) -> Event {
    Event::MouseWheel {
        unit: egui::MouseWheelUnit::Line,
        delta,
        phase: egui::TouchPhase::Move,
        source: egui::MouseWheelSource::Wheel,
        modifiers,
    }
}

/// Two fingers on a touchpad went so many points, or the momentum after them.
fn fingers(delta: egui::Vec2, modifiers: Modifiers) -> Event {
    scroll(delta, modifiers, egui::MouseWheelSource::Trackpad)
}

fn coasting(delta: egui::Vec2) -> Event {
    scroll(delta, Modifiers::NONE, egui::MouseWheelSource::Momentum)
}

fn scroll(delta: egui::Vec2, modifiers: Modifiers, source: egui::MouseWheelSource) -> Event {
    Event::MouseWheel {
        unit: egui::MouseWheelUnit::Point,
        delta,
        phase: egui::TouchPhase::Move,
        source,
        modifiers,
    }
}

fn cube(side: f64) -> Scene {
    let mut b = demo::Builder::default();
    let h = side / 2.0;
    b.block("cube", [-h; 3], [h; 3]);
    b.finish("cube.datum")
}

fn length(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn back(c: &Camera) -> [f64; 3] {
    let d: [f64; 3] = std::array::from_fn(|k| c.eye[k] - c.target[k]);
    let l = d.iter().map(|x| x * x).sum::<f64>().sqrt();
    d.map(|x| x / l)
}

#[test]
fn no_scene_and_an_empty_scene_are_fine_and_the_first_real_one_is_framed() {
    let mut w = Window::new();
    assert_eq!(w.settle(), ViewportOutput::default());
    assert_eq!(w.view.camera(), None);
    w.view.set_scene(Arc::new(Scene::default()));
    w.drag(PointerButton::Primary, MIDDLE, vec2(50.0, 10.0));
    w.click(MIDDLE);
    w.view.look_from(NamedView::Top, &[3, 9], &Look::default());
    w.settle();

    w.view.set_scene(Arc::new(cube(40.0)));
    w.settle();
    let c = w.camera();
    assert!(c.height > 40.0 && c.height < 120.0, "{c:?}");
    assert!(!c.perspective, "orthographic by default");
    let hit = w.click(MIDDLE).click.unwrap().hit;
    assert!(hit.is_some());
}

#[test]
fn another_scene_keeps_the_camera() {
    let mut w = Window::with_cube();
    w.drag(PointerButton::Secondary, MIDDLE, vec2(120.0, 60.0));
    let before = w.camera();
    w.view.set_scene(Arc::new(cube(500.0)));
    w.settle();
    assert_eq!(w.camera(), before);
}

#[test]
fn a_click_reports_what_it_hit_and_moves_nothing() {
    let mut w = Window::with_cube();
    let before = w.camera();
    let click = w.click(MIDDLE).click.unwrap();
    let hit = click.hit.unwrap();
    assert!((hit.point[1] + 20.0).abs() < 1e-6, "{:?}", hit.point);
    assert_eq!(
        (click.double, click.alt, click.shift),
        (false, false, false)
    );
    let again = w.click(MIDDLE).click.unwrap();
    assert!(again.double);
    let beside = w.click(pos2(30.0, 560.0)).click.unwrap();
    assert_eq!(beside.hit, None);
    assert_eq!(w.camera(), before);
}

#[test]
fn the_keys_held_come_with_the_click() {
    let mut w = Window::with_cube();
    w.frame(vec![Event::ModifiersChanged(Modifiers::ALT)]);
    let click = w.click(MIDDLE).click.unwrap();
    assert!(click.alt && !click.shift);
}

/// Rhino turns the model around the middle of the picture, wherever one drags.
#[test]
fn a_right_drag_turns_around_the_middle_of_the_picture() {
    let turned = |at: Pos2| {
        let mut w = Window::with_cube();
        let before = w.camera();
        let out = w.drag(PointerButton::Secondary, at, vec2(60.0, 40.0));
        assert!(out.camera_moved && out.click.is_none());
        assert_eq!(w.cursor, egui::CursorIcon::Grabbing);
        assert_ne!(back(&before), back(&w.camera()));
        assert_eq!(before.height, w.camera().height);
        w.camera()
    };
    let after = turned(MIDDLE);
    // It was framed, so that is the middle of the cube: it does not swing out of the picture.
    assert!(length(after.target) < 1e-9, "{after:?}");
    for at in [pos2(330.0, 260.0), pos2(20.0, 580.0)] {
        let other = turned(at);
        let apart = [0, 1, 2].map(|k| other.eye[k] - after.eye[k]);
        // The pointer's places are rounded.
        assert!(length(apart) < 1e-3, "from {at}: {other:?}");
    }
}

#[test]
fn turning_goes_on_over_the_top_and_around_the_same_point() {
    let mut w = Window::with_cube();
    let mut upside_down = false;
    // 0.4 degrees per point: eighteen drags are twice around.
    for _ in 0..18 {
        w.drag(PointerButton::Secondary, MIDDLE, vec2(0.0, 100.0));
        let c = w.camera();
        assert!(length(c.target) < 1e-6, "{c:?}");
        upside_down |= c.up[2] < -0.5;
    }
    assert!(upside_down);
    assert!((back(&w.camera())[1] + 1.0).abs() < 1e-6, "twice around");
}

/// About the axes of the screen: the model can be tilted, and Shift stands it up again.
#[test]
fn a_right_drag_tilts_the_model_and_shift_stands_it_up() {
    let mut w = Window::with_cube();
    w.drag(PointerButton::Secondary, MIDDLE, vec2(0.0, 100.0));
    assert!(w.camera().up[0].abs() < 1e-9, "level so far");
    let up = w.camera().up;
    w.drag(PointerButton::Secondary, MIDDLE, vec2(120.0, 0.0));
    let c = w.camera();
    let apart = [0, 1, 2].map(|k| c.up[k] - up[k]);
    assert!(
        length(apart) < 1e-9,
        "it turned about the upright of the screen: {c:?}"
    );
    // The Z axis leans to the side in the picture now.
    let b = back(&c);
    let right_z = c.up[0] * b[1] - c.up[1] * b[0];
    assert!(right_z.abs() > 0.2, "{c:?}");

    // What comes right after two fingers are lifted is momentum.
    w.frame(vec![Event::PointerMoved(MIDDLE)]);
    for _ in 0..30 {
        w.frame(vec![]);
    }
    for _ in 0..20 {
        w.frame(vec![fingers(vec2(8.0, 0.0), Modifiers::SHIFT)]);
    }
    let c = w.camera();
    let b = back(&c);
    let right_z = c.up[0] * b[1] - c.up[1] * b[0];
    assert!(right_z.abs() < 1e-9 && c.up[2] > 0.0, "{c:?}");
}

/// After zooming in on a detail the middle is where the detail is, not deep inside the model.
#[test]
fn who_looks_at_a_detail_turns_around_that() {
    for perspective in [false, true] {
        let mut w = Window::with_cube();
        w.view.set_camera(Camera {
            perspective,
            ..w.camera()
        });
        w.settle();
        w.frame(vec![Event::PointerMoved(pos2(480.0, 220.0))]);
        w.frame(vec![Event::Zoom(4.0)]);
        w.frame(vec![fingers(vec2(-60.0, 30.0), Modifiers::NONE)]);
        for _ in 0..10 {
            w.frame(vec![]);
        }
        let seen = |w: &mut Window| {
            let out = w.frame(vec![Event::PointerMoved(MIDDLE)]);
            out.hover.expect("the cube is there").point
        };
        let detail = seen(&mut w);
        assert!((detail[1] + 20.0).abs() < 1e-6 && detail[0].abs() > 1.0);
        // Again and again: it stays the same point.
        for by in [vec2(60.0, 40.0), vec2(-30.0, 50.0), vec2(20.0, -30.0)] {
            w.drag(PointerButton::Secondary, pos2(200.0, 200.0), by);
            let now = seen(&mut w);
            for k in 0..3 {
                assert!((detail[k] - now[k]).abs() < 1e-3, "{detail:?} {now:?}");
            }
        }
    }
}

/// What a panel covers is not part of the picture one looks at.
#[test]
fn the_middle_is_that_of_what_is_not_covered() {
    let mut w = Window::with_cube();
    w.look.covered = Covered {
        left: 300.0,
        right: 0.0,
        top: 50.0,
    };
    let look = w.look.clone();
    w.view.fit(&[], &look);
    w.settle();
    let middle = pos2(550.0, 325.0);
    w.drag(PointerButton::Secondary, MIDDLE, vec2(225.0, 0.0));
    let out = w.frame(vec![Event::PointerMoved(middle)]);
    let side = out.hover.unwrap().point;
    // A quarter turn, and the middle of the cube is still behind that pixel.
    assert!((side[0] + 20.0).abs() < 1e-6, "{side:?}");
    assert!(side[1].abs() < 1e-3 && side[2].abs() < 1e-3, "{side:?}");
}

/// The window or the message box grew: what was framed is still what one turns around.
#[test]
fn a_view_that_gets_a_little_lower_keeps_what_it_turns_around() {
    let mut w = Window::with_cube();
    w.below = 40.0;
    w.settle();
    let deep = |w: &Window| w.camera().target[1];
    let before = deep(&w);
    w.drag(PointerButton::Secondary, MIDDLE, vec2(450.0, 0.0));
    // Half a turn around the middle of the cube, not around its front.
    assert!((deep(&w) - before).abs() < 1e-6, "{:?}", w.camera());
    assert!((back(&w.camera())[1] - 1.0).abs() < 1e-6);
}

#[test]
fn perspective_changes_nothing_about_what_is_turned_around() {
    for sides in [[true, false], [false, true]] {
        let mut w = Window::with_cube();
        for perspective in sides {
            w.view.set_camera(Camera {
                perspective,
                ..w.camera()
            });
            w.settle();
            w.drag(
                PointerButton::Secondary,
                pos2(200.0, 200.0),
                vec2(200.0, 60.0),
            );
            let c = w.camera();
            assert!(
                length(c.target) < 1e-6,
                "still the middle of the cube: {c:?}"
            );
        }
    }
}

/// The next build of the same thing goes on turning around the same point; another model that is
/// somewhere else does not swing around where the old one was.
#[test]
fn a_model_somewhere_else_is_turned_around_what_one_sees_of_it() {
    let mut w = Window::with_cube();
    w.view.set_scene(Arc::new(cube(44.0)));
    w.settle();
    w.drag(PointerButton::Secondary, MIDDLE, vec2(225.0, 0.0));
    assert!(length(w.camera().target) < 1e-6);

    let mut w = Window::with_cube();
    let mut b = demo::Builder::default();
    b.block("far", [-20.0, 180.0, -20.0], [20.0, 220.0, 20.0]);
    w.view.set_scene(Arc::new(b.finish("far.datum")));
    w.settle();
    w.drag(PointerButton::Secondary, MIDDLE, vec2(225.0, 0.0));
    let out = w.frame(vec![Event::PointerMoved(MIDDLE)]);
    assert!(out.hover.is_some(), "it is still in the middle");
}

/// The same as two fingers on a touchpad with Shift: as in Fusion.
#[test]
fn shift_and_a_right_drag_turn_around_the_grabbed_point() {
    let mut w = Window::with_cube();
    let at = pos2(330.0, 260.0);
    let grabbed = w.frame(vec![Event::PointerMoved(at)]).hover.unwrap().point;
    let before = w.camera();
    w.frame(vec![Event::ModifiersChanged(Modifiers::SHIFT)]);
    let out = w.drag(PointerButton::Secondary, at, vec2(60.0, 40.0));
    assert!(out.camera_moved && out.click.is_none());
    let after = w.camera();
    assert_ne!(back(&before), back(&after));
    assert_eq!(before.height, after.height);
    // The same point is still at the same pixel.
    let out = w.frame(vec![Event::PointerMoved(at)]);
    let now = out.hover.unwrap().point;
    for k in 0..3 {
        assert!((grabbed[k] - now[k]).abs() < 1e-3, "{grabbed:?} {now:?}");
    }
    // And it stops where one looks straight down.
    w.drag(PointerButton::Secondary, at, vec2(0.0, 500.0));
    assert!((back(&w.camera())[2] - 1.0).abs() < 1e-9);
}

#[test]
fn a_plain_left_drag_does_nothing_and_is_no_click() {
    let mut w = Window::with_cube();
    let before = w.camera();
    let out = w.drag(PointerButton::Primary, MIDDLE, vec2(60.0, 40.0));
    assert!(!out.camera_moved && out.click.is_none());
    assert_eq!(w.camera(), before);
    assert_eq!(w.cursor, egui::CursorIcon::Default, "nothing is grabbed");
    assert!(w.click(MIDDLE).click.is_some(), "a click still is one");
}

#[test]
fn a_right_click_does_nothing() {
    let mut w = Window::with_cube();
    let before = w.camera();
    w.frame(vec![Event::PointerMoved(MIDDLE)]);
    for pressed in [true, false] {
        let out = w.frame(vec![press(MIDDLE, PointerButton::Secondary, pressed)]);
        assert_eq!(out.click, None);
    }
    w.settle();
    assert_eq!(w.camera(), before);
}

/// macOS makes a right click of it, but the browser still calls the button the left one.
#[test]
fn ctrl_and_the_left_button_are_the_right_one_on_a_mac() {
    let ctrl = |pressed| Event::PointerButton {
        pos: MIDDLE,
        button: PointerButton::Primary,
        pressed,
        // Let go of the key before the button.
        modifiers: if pressed {
            Modifiers::CTRL
        } else {
            Modifiers::NONE
        },
    };
    for mac in [true, false] {
        let mut w = Window::with_cube();
        if mac {
            w.ctx.set_os(egui::os::OperatingSystem::Mac);
        }
        w.frame(vec![Event::PointerMoved(MIDDLE)]);
        w.frame(vec![ctrl(true)]);
        let out = w.frame(vec![ctrl(false)]);
        assert_eq!(out.click.is_some(), !mac);

        let before = back(&w.camera());
        w.frame(vec![ctrl(true)]);
        w.frame(vec![Event::PointerMoved(MIDDLE + vec2(40.0, 10.0))]);
        w.frame(vec![Event::PointerMoved(MIDDLE + vec2(60.0, 20.0))]);
        let out = w.frame(vec![ctrl(false)]);
        assert_eq!(out.click, None);
        assert_eq!(back(&w.camera()) != before, mac);
    }
}

/// Two fingers pressed are the right button, and macOS scrolls along with it.
#[test]
fn scrolling_with_a_button_held_changes_nothing() {
    let by = vec2(60.0, 40.0);
    let mut calm = Window::with_cube();
    calm.drag(PointerButton::Secondary, MIDDLE, by);

    let mut w = Window::with_cube();
    let scroll = || fingers(vec2(9.0, 30.0), Modifiers::NONE);
    w.frame(vec![Event::PointerMoved(MIDDLE)]);
    w.frame(vec![press(MIDDLE, PointerButton::Secondary, true)]);
    for part in [0.1, 0.5, 1.0] {
        let moved = Event::PointerMoved(MIDDLE + by * part);
        w.frame(vec![
            scroll(),
            moved,
            wheel(vec2(0.0, 1.0), Modifiers::NONE),
        ]);
    }
    let up = press(MIDDLE + by, PointerButton::Secondary, false);
    w.frame(vec![scroll(), up]);
    for _ in 0..5 {
        w.frame(vec![coasting(vec2(9.0, 30.0))]);
    }
    w.settle();
    let (now, calm) = (w.camera(), calm.camera());
    assert_eq!(now.height, calm.height);
    for k in 0..3 {
        assert!((now.eye[k] - calm.eye[k]).abs() < 1e-6, "{now:?} {calm:?}");
    }
}

/// Everything that scrolls does what it should, and a click is one.
fn works(w: &mut Window, buttons: &mut Buttons, after: &str) {
    for (what, event) in [
        ("the wheel", wheel(vec2(0.0, 1.0), Modifiers::NONE)),
        ("two fingers", fingers(vec2(20.0, 9.0), Modifiers::NONE)),
        ("a pinch", Event::Zoom(1.2)),
    ] {
        let before = w.camera();
        w.page(buttons, vec![event]);
        for _ in 0..10 {
            w.page(buttons, vec![]);
        }
        assert_ne!(w.camera(), before, "{what} after {after}");
    }
    buttons.heard(0, true);
    w.page(buttons, vec![press(MIDDLE, PointerButton::Primary, true)]);
    buttons.heard(0, false);
    let out = w.page(buttons, vec![press(MIDDLE, PointerButton::Primary, false)]);
    assert!(out.click.is_some(), "a click after {after}");
}

/// Shift and a right drag in Firefox: its menu opens and takes the release. The first the page
/// hears afterwards is the mouse moving with no button down.
#[test]
fn a_release_that_went_to_the_browsers_menu_is_made_up_for() {
    for button in [PointerButton::Secondary, PointerButton::Middle] {
        let mut w = Window::with_cube();
        let mut buttons = Buttons::default();
        w.page(&mut buttons, vec![Event::PointerMoved(MIDDLE)]);
        buttons.heard(0, true);
        w.page(&mut buttons, vec![press(MIDDLE, button, true)]);
        let mut at = MIDDLE;
        for _ in 0..3 {
            at += vec2(15.0, 4.0);
            let out = w.page(&mut buttons, vec![Event::PointerMoved(at)]);
            assert!(out.click.is_none());
        }
        let held = w.camera();
        assert_ne!(held, Window::with_cube().camera(), "held, it drags");

        buttons.heard(0, false);
        let out = w.page(&mut buttons, vec![Event::PointerMoved(MIDDLE)]);
        assert_eq!((w.camera(), out.click), (held, None));
        assert!(out.hover.is_some());
        works(&mut w, &mut buttons, "a menu");
    }
}

/// The menu is closed with Esc and the hand stays where it is: the wheel is the first to tell.
#[test]
fn the_wheel_works_at_once_where_the_pointer_was_left() {
    for event in [wheel(vec2(0.0, 1.0), Modifiers::NONE), Event::Zoom(1.2)] {
        let mut w = Window::with_cube();
        let mut buttons = Buttons::default();
        w.page(&mut buttons, vec![Event::PointerMoved(MIDDLE)]);
        buttons.heard(0, true);
        w.page(
            &mut buttons,
            vec![press(MIDDLE, PointerButton::Secondary, true)],
        );
        w.page(&mut buttons, vec![Event::PointerGone]);
        let before = w.camera();
        buttons.back(MIDDLE);
        w.page(&mut buttons, vec![event]);
        w.settle();
        assert!(w.camera().height < before.height);
        works(&mut w, &mut buttons, "Esc");
    }
}

/// The system takes a touch over: neither a release nor a click. The press may come twice, once
/// for the pointer and once for the touch.
#[test]
fn a_cancelled_touch_holds_nothing_and_clicks_nothing() {
    let touch = |phase| Event::Touch {
        device_id: egui::TouchDeviceId(0),
        id: egui::TouchId(0),
        phase,
        pos: MIDDLE,
        force: None,
    };
    let pressed = || press(MIDDLE, PointerButton::Primary, true);
    for frames in [
        vec![
            vec![pressed()],
            vec![pressed(), touch(egui::TouchPhase::Start)],
            vec![],
        ],
        vec![
            vec![pressed()],
            vec![pressed(), touch(egui::TouchPhase::Start)],
        ],
    ] {
        let mut w = Window::with_cube();
        let mut buttons = Buttons::default();
        buttons.heard(7, true);
        let last = frames.len() - 1;
        for (i, mut events) in frames.into_iter().enumerate() {
            if i == last {
                buttons.heard(7, false);
                events.push(touch(egui::TouchPhase::Cancel));
                events.push(wheel(vec2(0.0, 1.0), Modifiers::NONE));
            }
            let before = w.camera();
            let out = w.page(&mut buttons, events);
            assert_eq!(out.click, None);
            if i == last {
                w.settle();
                assert!(w.camera().height < before.height, "the same frame's wheel");
            }
        }
        works(&mut w, &mut buttons, "a cancelled touch");
    }
}

#[test]
fn a_button_that_is_held_stays_so_and_a_lost_one_leaves_no_pointer_behind() {
    let mut w = Window::with_cube();
    let mut buttons = Buttons::default();
    w.page(&mut buttons, vec![Event::PointerMoved(MIDDLE)]);
    buttons.heard(0, true);
    w.page(
        &mut buttons,
        vec![press(MIDDLE, PointerButton::Secondary, true)],
    );
    // One more finger comes and goes.
    buttons.heard(5, true);
    w.page(&mut buttons, vec![]);
    buttons.heard(5, false);
    let before = w.camera();
    w.page(
        &mut buttons,
        vec![Event::PointerMoved(MIDDLE + vec2(30.0, 8.0))],
    );
    assert_ne!(w.camera(), before, "it still turns");

    // Out of the window, and another one comes to the front.
    w.page(&mut buttons, vec![Event::PointerGone]);
    buttons.lost();
    w.page(&mut buttons, vec![Event::WindowFocused(false)]);
    assert!(!w
        .ctx
        .input(|i| i.pointer.any_down() || i.pointer.has_pointer()));

    // Two buttons: the browser tells of the first press and the last release only.
    w.page(&mut buttons, vec![Event::PointerMoved(MIDDLE)]);
    buttons.heard(0, true);
    w.page(
        &mut buttons,
        vec![press(MIDDLE, PointerButton::Primary, true)],
    );
    buttons.heard(0, false);
    w.page(
        &mut buttons,
        vec![press(MIDDLE, PointerButton::Secondary, false)],
    );
    works(&mut w, &mut buttons, "two buttons");
}

#[test]
fn middle_and_shift_drags_move_the_model_with_the_pointer() {
    for (button, shift) in [
        (PointerButton::Middle, false),
        (PointerButton::Primary, true),
    ] {
        let mut w = Window::with_cube();
        let held = if shift {
            Modifiers::SHIFT
        } else {
            Modifiers::NONE
        };
        w.frame(vec![Event::ModifiersChanged(held)]);
        let grabbed = w
            .frame(vec![Event::PointerMoved(MIDDLE)])
            .hover
            .unwrap()
            .point;
        let before = w.camera();
        let by = vec2(90.0, -35.0);
        w.drag(button, MIDDLE, by);
        let after = w.camera();
        assert_eq!(back(&before), back(&after), "{button:?} must not turn");
        let now = w
            .frame(vec![Event::PointerMoved(MIDDLE + by)])
            .hover
            .unwrap()
            .point;
        for k in 0..3 {
            assert!((grabbed[k] - now[k]).abs() < 1e-3, "{button:?} {now:?}");
        }
    }
}

#[test]
fn the_wheel_zooms_to_the_pointer_and_with_shift_moves() {
    let mut w = Window::with_cube();
    let at = pos2(300.0, 350.0);
    let under = w.frame(vec![Event::PointerMoved(at)]).hover.unwrap().point;
    let before = w.camera();
    w.frame(vec![wheel(vec2(0.0, 1.0), Modifiers::NONE)]);
    w.settle();
    let after = w.camera();
    let factor = before.height / after.height;
    assert!((1.1..1.35).contains(&factor), "a notch zooms by {factor}");
    let now = w.frame(vec![Event::PointerMoved(at)]).hover.unwrap().point;
    for k in 0..3 {
        assert!((under[k] - now[k]).abs() < 1e-3, "{under:?} {now:?}");
    }

    // Pinching on a touch pad arrives as a zoom factor and is taken as it is.
    w.frame(vec![Event::Zoom(1.5)]);
    w.settle();
    assert!((after.height / w.camera().height - 1.5).abs() < 1e-3);

    let before = w.camera();
    w.frame(vec![
        Event::ModifiersChanged(Modifiers::SHIFT),
        wheel(vec2(0.0, 1.0), Modifiers::SHIFT),
    ]);
    w.settle();
    let after = w.camera();
    assert_eq!(before.height, after.height);
    assert_ne!(before.target, after.target);
}

#[test]
fn two_fingers_on_a_touchpad_move_the_model_with_them() {
    let mut w = Window::with_cube();
    let at = pos2(390.0, 280.0);
    let grabbed = w.frame(vec![Event::PointerMoved(at)]).hover.unwrap().point;
    let before = w.camera();
    let mut sum = egui::Vec2::ZERO;
    // Small steps and large ones, and two in one frame. The first are the fastest.
    for d in [vec2(30.0, -17.0), vec2(12.0, 9.0), vec2(-1.0, -2.0)] {
        let out = w.frame(vec![
            fingers(d, Modifiers::NONE),
            fingers(d, Modifiers::NONE),
        ]);
        assert!(out.camera_moved && out.click.is_none());
        assert_eq!(
            out.hover, None,
            "what passes under the pointer is not meant"
        );
        sum += 2.0 * d;
    }
    let after = w.camera();
    w.settle();
    assert_eq!(w.camera(), after, "nothing is left to come");
    assert_eq!((after.height, back(&after)), (before.height, back(&before)));
    // Afterwards the pointer counts again. What it was on went along, point by point.
    for _ in 0..10 {
        w.frame(vec![]);
    }
    let now = w.frame(vec![Event::PointerMoved(at + sum)]).hover;
    let now = now.unwrap().point;
    for k in 0..3 {
        assert!((grabbed[k] - now[k]).abs() < 1e-3, "{grabbed:?} {now:?}");
    }
}

#[test]
fn shift_and_two_fingers_turn_around_the_point_under_the_pointer() {
    let mut w = Window::with_cube();
    let at = pos2(330.0, 260.0);
    let pivot = w.frame(vec![Event::PointerMoved(at)]).hover.unwrap().point;
    let before = w.camera();
    for _ in 0..4 {
        w.frame(vec![fingers(vec2(15.0, 10.0), Modifiers::SHIFT)]);
    }
    let after = w.camera();
    assert_eq!(before.height, after.height);
    // As far as a drag with the button held.
    let mut dragged = Window::with_cube();
    dragged.frame(vec![Event::ModifiersChanged(Modifiers::SHIFT)]);
    dragged.drag(PointerButton::Secondary, at, vec2(60.0, 40.0));
    for k in 0..3 {
        assert!((back(&after)[k] - back(&dragged.camera())[k]).abs() < 1e-6);
    }
    for _ in 0..10 {
        w.frame(vec![]);
    }
    let now = w.frame(vec![Event::PointerMoved(at)]).hover.unwrap().point;
    for k in 0..3 {
        assert!((pivot[k] - now[k]).abs() < 1e-3, "{pivot:?} {now:?}");
    }
}

#[test]
fn momentum_stops_for_a_click_a_key_and_the_camera() {
    let key = Event::Key {
        key: egui::Key::F,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: Modifiers::NONE,
    };
    let push = vec2(0.0, 40.0);
    for stop in [
        Some(key),
        Some(press(MIDDLE, PointerButton::Primary, true)),
        None,
    ] {
        let mut w = Window::with_cube();
        w.frame(vec![Event::PointerMoved(MIDDLE)]);
        w.frame(vec![fingers(push, Modifiers::NONE)]);
        let before = w.camera();
        w.frame(vec![coasting(push)]);
        let carried = w.camera();
        assert!(carried.target[2] > before.target[2] + 1.0, "it coasts");

        let goal = match &stop {
            Some(event) => {
                w.frame(vec![event.clone()]);
                carried
            }
            None => {
                w.view.look_from(NamedView::Top, &[], &Look::default());
                let mut calm = Window::with_cube();
                calm.view.look_from(NamedView::Top, &[], &Look::default());
                calm.settle();
                calm.camera()
            }
        };
        w.frame(vec![press(MIDDLE, PointerButton::Primary, false)]);
        for _ in 0..40 {
            w.frame(vec![coasting(push)]);
        }
        assert_eq!(w.camera(), goal, "after {stop:?}");
        w.frame(vec![fingers(push, Modifiers::NONE)]);
        assert_ne!(w.camera(), goal, "new fingers count");
    }
}

#[test]
fn scrolling_that_began_beside_the_view_leaves_it_alone() {
    let mut w = Window::with_cube();
    w.below = 100.0;
    w.frame(vec![Event::PointerMoved(pos2(400.0, 550.0))]);
    w.settle();
    let before = w.camera();
    w.frame(vec![fingers(vec2(0.0, 20.0), Modifiers::NONE)]);
    w.frame(vec![Event::PointerMoved(MIDDLE)]);
    w.frame(vec![fingers(vec2(0.0, 20.0), Modifiers::NONE)]);
    w.frame(vec![coasting(vec2(0.0, 20.0))]);
    assert_eq!(w.camera(), before);
}

#[test]
fn the_user_can_say_what_they_scroll_with() {
    let mut w = Window::with_cube();
    w.frame(vec![Event::PointerMoved(MIDDLE)]);
    let before = w.camera();
    w.view.set_scrolling(Scrolling::Touchpad);
    w.frame(vec![wheel(vec2(0.0, 1.0), Modifiers::NONE)]);
    let moved = w.camera();
    assert_eq!(moved.height, before.height);
    assert_ne!(moved.target, before.target);
    w.view.set_scrolling(Scrolling::Mouse);
    w.frame(vec![fingers(vec2(0.0, 30.0), Modifiers::NONE)]);
    w.settle();
    assert!(w.camera().height < moved.height);
}

#[test]
fn the_view_cube_turns_the_model_and_is_not_clicked_through() {
    let mut w = Window::with_cube();
    // Seen from the front the cube shows its front; its right rim leads to the corner view.
    let cube = pos2(SIZE[0] - 69.0, 69.0);
    let out = w.click(cube + vec2(26.0, -26.0));
    assert!(out.click.is_none(), "the model behind it was not clicked");
    assert!(out.camera_moved);
    w.settle();
    let b = back(&w.camera());
    for (k, sign) in [1.0, -1.0, 1.0].into_iter().enumerate() {
        assert!((b[k] - sign / 3.0_f64.sqrt()).abs() < 1e-9, "{b:?}");
    }
    let height = w.camera().height;
    assert!(height > 40.0 && height < 120.0, "framed: {height}");
}

#[test]
fn dragging_the_view_cube_turns_the_model_too() {
    let mut w = Window::with_cube();
    let before = back(&w.camera());
    let cube = pos2(SIZE[0] - 69.0, 69.0);
    let out = w.drag(PointerButton::Primary, cube, vec2(-40.0, 30.0));
    assert!(out.camera_moved && out.click.is_none());
    assert_ne!(before, back(&w.camera()));
}

#[test]
fn two_fingers_on_a_touch_screen_move_and_zoom_but_do_not_turn() {
    let mut w = Window::with_cube();
    let before = w.camera();
    let touch = |finger: u64, phase, pos: Pos2| Event::Touch {
        device_id: egui::TouchDeviceId(0),
        id: egui::TouchId(finger),
        phase,
        pos,
        force: None,
    };
    // As a browser sends it: the first finger is the pointer as well.
    let (a, b) = (pos2(350.0, 300.0), pos2(450.0, 300.0));
    w.frame(vec![
        touch(0, egui::TouchPhase::Start, a),
        Event::PointerMoved(a),
        press(a, PointerButton::Primary, true),
    ]);
    w.frame(vec![touch(1, egui::TouchPhase::Start, b)]);
    let mut moved = false;
    for i in 1..=20 {
        // Apart to twice the distance, and down.
        let d = 2.5 * i as f32;
        let (a, b) = (a + vec2(-d, d), b + vec2(d, d));
        let out = w.frame(vec![
            touch(0, egui::TouchPhase::Move, a),
            Event::PointerMoved(a),
            touch(1, egui::TouchPhase::Move, b),
        ]);
        moved |= out.camera_moved;
    }
    let after = w.camera();
    assert!(moved);
    assert_eq!(back(&before), back(&after));
    let factor = before.height / after.height;
    assert!((1.7..2.2).contains(&factor), "{factor}");
    assert!(after.target[2] > before.target[2] + 1.0, "{after:?}");
}

#[test]
fn one_finger_on_a_touch_screen_turns() {
    let mut w = Window::with_cube();
    let before = w.camera();
    let touch = |phase, pos: Pos2| Event::Touch {
        device_id: egui::TouchDeviceId(0),
        id: egui::TouchId(0),
        phase,
        pos,
        force: None,
    };
    w.frame(vec![
        touch(egui::TouchPhase::Start, MIDDLE),
        Event::PointerMoved(MIDDLE),
        press(MIDDLE, PointerButton::Primary, true),
    ]);
    for i in 1..=5 {
        let at = MIDDLE + vec2(12.0, 4.0) * i as f32;
        w.frame(vec![
            touch(egui::TouchPhase::Move, at),
            Event::PointerMoved(at),
        ]);
    }
    assert_ne!(back(&w.camera()), back(&before));
}

/// On a touch screen there is no Shift to add something with.
#[test]
fn a_finger_that_rests_on_something_is_a_click_with_shift() {
    for pointing in [false, true] {
        let mut w = Window::with_cube();
        if pointing {
            w.look.pointing = Some(Pointing {
                aim: Aim {
                    snaps: Snaps::NONE,
                    from: None,
                    line: None,
                    plane: Plane::facing([0.0, 0.0, 1.0], [0.0; 3]),
                },
                shape: Default::default(),
                points: vec![],
                sure: true,
                lifting: false,
            });
        }
        let before = w.camera();
        let touch = |phase| Event::Touch {
            device_id: egui::TouchDeviceId(0),
            id: egui::TouchId(0),
            phase,
            pos: MIDDLE,
            force: None,
        };
        let mut clicks = Vec::new();
        clicks.extend(
            w.frame(vec![
                press(MIDDLE, PointerButton::Primary, true),
                touch(egui::TouchPhase::Start),
            ])
            .click,
        );
        for _ in 0..60 {
            clicks.extend(w.frame(vec![]).click);
        }
        clicks.extend(
            w.frame(vec![
                press(MIDDLE, PointerButton::Primary, false),
                Event::PointerGone,
                touch(egui::TouchPhase::End),
            ])
            .click,
        );
        // One, and none for a point to measure: that is where the finger is lifted soon.
        assert_eq!(clicks.len(), usize::from(!pointing));
        assert!(clicks.iter().all(|c| c.shift && c.hit.is_some()));
        assert_eq!(w.camera(), before);
    }
}

/// One finger rests, the other one zooms: as eframe sends it, which presses the button again when
/// the second finger comes down.
#[test]
fn a_finger_that_rests_during_a_pinch_selects_nothing() {
    // Longer than it takes to be held, and as short as a click.
    for frames in [60, 6] {
        let mut w = Window::with_cube();
        let before = w.camera().height;
        let touch = |id: u64, phase, pos| Event::Touch {
            device_id: egui::TouchDeviceId(0),
            id: egui::TouchId(id),
            phase,
            pos,
            force: None,
        };
        let down = press(MIDDLE, PointerButton::Primary, true);
        let mut other = pos2(500.0, 200.0);
        let mut all = vec![
            vec![down.clone(), touch(0, egui::TouchPhase::Start, MIDDLE)],
            vec![],
            vec![down, touch(1, egui::TouchPhase::Start, other)],
        ];
        for _ in 0..frames {
            other += vec2(2.0, -1.0);
            all.push(vec![
                Event::PointerMoved(MIDDLE),
                touch(0, egui::TouchPhase::Move, MIDDLE),
                touch(1, egui::TouchPhase::Move, other),
            ]);
        }
        // The other one goes first, and the one that rests stays a little.
        all.push(vec![touch(1, egui::TouchPhase::End, other)]);
        all.extend(vec![vec![]; frames]);
        all.push(vec![
            press(MIDDLE, PointerButton::Primary, false),
            Event::PointerGone,
            touch(0, egui::TouchPhase::End, MIDDLE),
        ]);
        for events in all {
            assert_eq!(w.frame(events).click, None);
        }
        assert!(w.camera().height < before);
        // The next tap is one, and the first of two, not the second.
        w.frame(vec![
            press(MIDDLE, PointerButton::Primary, true),
            touch(2, egui::TouchPhase::Start, MIDDLE),
        ]);
        let out = w.frame(vec![
            press(MIDDLE, PointerButton::Primary, false),
            Event::PointerGone,
            touch(2, egui::TouchPhase::End, MIDDLE),
        ]);
        assert!(!out.click.expect("a tap").double);
    }
}

#[test]
fn the_view_cube_makes_room_for_the_tools() {
    let mut w = Window::with_cube();
    w.look.cube_down = 100.0;
    let out = w.click(pos2(SIZE[0] - 69.0, 69.0 + 100.0) + vec2(26.0, -26.0));
    assert!(out.click.is_none() && out.camera_moved);
    let mut w = Window::with_cube();
    w.look.cube_down = 100.0;
    let out = w.click(pos2(SIZE[0] - 69.0, 40.0));
    assert!(out.click.is_some() && !out.camera_moved);
}

#[test]
fn at_rest_nothing_asks_for_another_frame() {
    let mut w = Window::with_cube();
    w.frame(vec![Event::PointerMoved(MIDDLE)]);
    w.settle();
    for _ in 0..3 {
        w.frame(vec![]);
        assert!(!w.repaint);
    }
    // The answer to a hover is a new look; the view asks for the frame that shows it.
    w.frame(vec![Event::PointerMoved(pos2(5.0, 5.0))]);
    w.settle();
    let out = w.frame(vec![Event::PointerMoved(MIDDLE)]);
    assert!(out.hover.is_some() && w.repaint);
}

#[test]
fn looking_at_a_node_frames_just_that_and_hidden_ones_do_not_count() {
    let mut b = demo::Builder::default();
    b.block("small", [0.0; 3], [10.0; 3]);
    b.block("big", [100.0; 3], [400.0; 3]);
    let mut w = Window::new();
    w.view.set_scene(Arc::new(b.finish("")));
    w.settle();
    let all = w.camera().height;

    w.view.look_from(NamedView::Top, &[0], &Look::default());
    w.settle();
    let c = w.camera();
    assert!(c.height < 15.0, "{c:?}");
    assert!((c.target[0] - 5.0).abs() < 1e-6 && (c.target[1] - 5.0).abs() < 1e-6);
    assert!(all > 300.0);

    let mut look = Look::default();
    look.hidden.insert(1);
    w.view.look_from(NamedView::Iso, &[], &look);
    w.settle();
    assert!(w.camera().height < 25.0);
}

#[test]
fn a_camera_set_by_the_app_arrives_and_a_drag_takes_over() {
    let mut w = Window::with_cube();
    let goal = Camera {
        eye: [100.0, 0.0, 0.0],
        target: [0.0; 3],
        up: [0.0, 0.0, 1.0],
        height: 77.0,
        perspective: true,
    };
    w.view.set_camera(goal);
    w.frame(vec![]);
    w.frame(vec![]);
    assert!(w.repaint, "on its way");
    w.settle();
    let c = w.camera();
    assert!((c.height - 77.0).abs() < 1e-9 && c.perspective);
    assert!((back(&c)[0] - 1.0).abs() < 1e-9);

    // Setting it before the first scene wins over the framing.
    let mut w = Window::new();
    w.view.set_camera(goal);
    w.view.set_scene(Arc::new(cube(1000.0)));
    w.settle();
    assert!((w.camera().height - 77.0).abs() < 1e-9);

    // Nonsense changes nothing.
    w.view.set_camera(Camera {
        height: f64::NAN,
        ..goal
    });
    w.settle();
    assert!((w.camera().height - 77.0).abs() < 1e-9);
}

#[test]
fn fitting_does_not_turn_and_keeps_clear_of_the_tools() {
    let mut w = Window::with_cube();
    w.look.covered.top = 200.0;
    w.view.set_camera(Camera {
        eye: [300.0, -300.0, 0.0],
        target: [200.0, -200.0, 0.0],
        up: [0.0, 0.0, 1.0],
        height: 7.0,
        perspective: false,
    });
    w.settle();
    let before = back(&w.camera());
    w.view.fit(&[], &w.look.clone());
    w.settle();
    let c = w.camera();
    let turned = (0..3).map(|k| (back(&c)[k] - before[k]).abs()).sum::<f64>();
    assert!(turned < 1e-9);
    // The upper edge of the 40 mm cube, in points from the top of the view.
    let scale = f64::from(SIZE[1]) / c.height;
    let upper = 300.0 - (20.0 - c.target[2]) * scale;
    assert!((200.0..260.0).contains(&upper), "{upper}");
    assert!(40.0 * scale > 300.0, "too small");
}

/// The message box grows while one types. Nothing may move under the pointer for that, until
/// the model would run out of the picture; and one who looks at a detail is left alone.
#[test]
fn the_model_stays_put_when_the_view_gets_a_little_lower() {
    let mut w = Window::with_cube();
    // Points of the screen per mm, and where the cube's middle is.
    let seen = |w: &Window| {
        let c = w.camera();
        let height = f64::from(SIZE[1] - w.below);
        let scale = height / c.height;
        (scale, height / 2.0 + c.target[2] * scale)
    };
    let before = seen(&w);
    for below in [22.0, 35.0] {
        w.below = below;
        w.frame(vec![]);
        let now = seen(&w);
        assert!((now.0 - before.0).abs() < 1e-9 && (now.1 - before.1).abs() < 1e-9);
        assert!(!w.repaint, "it moves at {below}");
    }
    w.below = 120.0;
    w.settle();
    let (scale, middle) = seen(&w);
    assert!(middle + 20.0 * scale < 480.0 && middle - 20.0 * scale > 0.0);
    assert!(scale < before.0);

    w.view.set_camera(Camera {
        height: 10.0,
        ..w.camera()
    });
    w.settle();
    let before = seen(&w);
    w.below = 0.0;
    w.settle();
    let now = seen(&w);
    assert!((now.0 - before.0).abs() < 1e-9 && (now.1 - before.1).abs() < 1e-9);
}

/// Full screen, and back.
#[test]
fn a_larger_window_shows_the_same_larger_and_fits_again_what_was_fitted() {
    let mut w = Window::with_cube();
    let sizes = [[1728.0, 1117.0], [1024.0, 700.0], [700.0, 900.0], SIZE];
    for size in sizes {
        w.size = size;
        w.frame(vec![]);
        // With the edges of the window, not after them.
        let now = w.camera();
        assert!(!w.repaint, "it moves on at {size:?}");
        w.view.fit(&[], &Look::default());
        w.settle();
        assert_eq!(now, w.camera(), "{size:?}");
    }
    // A line more under it in between does not count as a move.
    w.below = 40.0;
    w.settle();
    (w.size, w.below) = (sizes[0], 0.0);
    w.settle();
    let now = w.camera();
    w.view.fit(&[], &Look::default());
    w.settle();
    assert_eq!(now, w.camera());
    // But whoever moved the model has chosen how to look at it.
    w.drag(PointerButton::Middle, MIDDLE, vec2(30.0, 0.0));
    let moved = w.camera();
    w.size = SIZE;
    w.settle();
    assert_eq!(w.camera(), moved);

    let looking = Camera {
        target: [5.0, 0.0, 8.0],
        height: 12.0,
        ..w.camera()
    };
    w.view.set_camera(looking);
    w.settle();
    let before = w.camera();
    for size in sizes {
        w.size = size;
        w.settle();
        assert_eq!(w.camera(), before, "{size:?}");
    }
}

/// All panels go, and the 3D view has the whole window: the model grows from where it was.
#[test]
fn without_panels_the_model_glides_from_where_it_was() {
    let mut w = Window::with_cube();
    (w.below, w.beside) = (80.0, 250.0);
    w.settle();
    // A corner of the cube, in points of the window.
    let seen = |w: &Window| {
        let (c, height) = (w.camera(), f64::from(SIZE[1] - w.below));
        let scale = height / c.height;
        let middle = f64::from(SIZE[0] + w.beside) / 2.0;
        let x = middle + (20.0 - c.target[0]) * scale;
        (x, height / 2.0 - (20.0 - c.target[2]) * scale)
    };
    for (below, beside) in [(0.0, 0.0), (80.0, 250.0)] {
        let before = seen(&w);
        (w.below, w.beside) = (below, beside);
        w.frame(vec![]);
        let first = seen(&w);
        let jump = (first.0 - before.0).hypot(first.1 - before.1);
        assert!(jump < 12.0, "{before:?} {first:?}");
        w.settle();
        // It was fitted, so it is again.
        let there = w.camera();
        w.view.fit(&[], &Look::default());
        w.settle();
        assert_eq!(there, w.camera());
    }
    let detail = Camera {
        height: 12.0,
        ..w.camera()
    };
    w.view.set_camera(detail);
    w.settle();
    let before = w.camera();
    (w.below, w.beside) = (0.0, 0.0);
    w.settle();
    let now = w.camera();
    let off = (0..3).map(|k| (now.target[k] - before.target[k]).abs());
    assert!(off.sum::<f64>() < 1e-9 && (now.height - before.height).abs() < 1e-9);
}

#[test]
fn a_look_with_indices_of_another_scene_is_survived() {
    let mut w = Window::with_cube();
    w.look.hidden.insert(999);
    w.look.highlight.insert(12345);
    w.look.selected = vec![Marked::Node(77), Marked::Face(99), Marked::Edge(1000)];
    w.look.hovered = Some(Marked::Edge(4000));
    let out = w.click(MIDDLE);
    let hit = out.click.unwrap().hit.unwrap();
    assert!(matches!(hit.snap, Snap::Face(_)));
}

// ---- the arrow of the cut ----------------------------------------------------------------

/// The cube from the front, cut across `normal`. The arrow stands in the middle of the picture.
fn cut_cube(normal: [f64; 3], offset: f64) -> Window {
    let mut w = Window::with_cube();
    w.look.section = Some(SectionPlane { normal, offset });
    w.look.arrow = Some(CutArrow {
        at: Some([0.0, -20.0, 0.0]),
        node: None,
        cut: 1,
        reading: Reading {
            zero: 0.0,
            backwards: false,
            before: "X ",
            after: "",
        },
    });
    w.settle();
    w
}

impl Window {
    /// A frame, and what the app does with the answer: the plane goes where the arrow put it.
    fn pulled(&mut self, events: Vec<Event>) -> Option<Pull> {
        let out = self.frame(events);
        assert!(out.click.is_none() && out.hover.is_none() && !out.camera_moved);
        if let (Some(pull), Some(plane)) = (out.pull, &mut self.look.section) {
            plane.offset = pull.offset;
        }
        out.pull
    }

    fn take_arrow(&mut self, at: Pos2) {
        self.pulled(vec![Event::PointerMoved(at)]);
        let pull = self.pulled(vec![press(at, PointerButton::Primary, true)]);
        assert_eq!(pull.expect("the arrow is there").step, PullStep::Held);
    }

    fn let_go(&mut self, at: Pos2) -> Pull {
        let pull = self.pulled(vec![press(at, PointerButton::Primary, false)]);
        assert_eq!(pull.unwrap().step, PullStep::LetGo);
        pull.unwrap()
    }

    fn pull_arrow(&mut self, from: Pos2, by: egui::Vec2) -> f64 {
        self.take_arrow(from);
        for part in [0.01, 0.1, 0.5, 1.0] {
            self.pulled(vec![Event::PointerMoved(from + by * part)]);
        }
        self.let_go(from + by).offset
    }

    fn offset(&self) -> f64 {
        self.look.section.unwrap().offset
    }

    /// Where a point is seen, with the eye anywhere.
    fn seen(&self, p: [f64; 3]) -> Pos2 {
        let c = self.camera();
        let sub = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] { std::array::from_fn(|k| a[k] - b[k]) };
        let dot = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| a[k] * b[k]).sum::<f64>();
        let b = back(&c);
        let right = [
            c.up[1] * b[2] - c.up[2] * b[1],
            c.up[2] * b[0] - c.up[0] * b[2],
            c.up[0] * b[1] - c.up[1] * b[0],
        ];
        let d = sub(p, c.target);
        let mut scale = f64::from(SIZE[1]) / c.height;
        if c.perspective {
            let far = dot(sub(c.eye, c.target), b);
            scale *= far / (far - dot(d, b));
        }
        MIDDLE
            + vec2(
                (dot(d, right) * scale) as f32,
                (-dot(d, c.up) * scale) as f32,
            )
    }
}

const X: [f64; 3] = [1.0, 0.0, 0.0];

/// The plane goes as far as the pointer along the arrow, whatever it does across it, and at every
/// pixel ratio. Nothing else reacts (see `pulled`).
#[test]
fn pulling_the_arrow_moves_the_plane_with_the_pointer() {
    for ratio in [1.0, 1.25, 2.0, 3.0] {
        let mut w = cut_cube(X, 5.0);
        w.ratio = ratio;
        w.settle();
        let before = w.camera();
        let mm = before.height / f64::from(SIZE[1]);
        let on = w.seen([5.0, -20.0, 0.0]) + vec2(40.0, 3.0);
        let offset = w.pull_arrow(on, vec2(70.0, 45.0));
        assert!(
            (offset - (5.0 + 70.0 * mm)).abs() < 1e-3,
            "{ratio}: {offset}"
        );
        assert_eq!(w.camera(), before);
        // Where it is now it is taken again, and goes back.
        let offset = w.pull_arrow(on + vec2(70.0, 0.0), vec2(-70.0, -20.0));
        assert!((offset - 5.0).abs() < 1e-3, "{ratio}: {offset}");
        // The other half is gone: the arrow points there and the plane still follows.
        w.look.section = Some(SectionPlane {
            normal: [-1.0, 0.0, 0.0],
            offset: -5.0,
        });
        w.settle();
        let on = w.seen([5.0, -20.0, 0.0]) - vec2(40.0, 3.0);
        let offset = w.pull_arrow(on, vec2(-30.0, 0.0));
        assert!((offset - (-5.0 + 30.0 * mm)).abs() < 1e-3, "{offset}");
    }
}

/// Also where the arrow goes into the depth: what was grabbed is under the pointer.
#[test]
fn in_perspective_the_grabbed_point_stays_under_the_pointer() {
    let mut w = cut_cube(X, 5.0);
    let c = w.camera();
    w.view.set_camera(Camera {
        eye: [60.0, -90.0, 50.0],
        perspective: true,
        ..c
    });
    w.settle();
    let foot = |offset: f64| [offset, -20.0, 0.0];
    let dir = (w.seen(foot(6.0)) - w.seen(foot(5.0))).normalized();
    let on = w.seen(foot(5.0)) + dir * 40.0;
    w.take_arrow(on);
    for way in [12.0, 80.0, 150.0, -90.0, -200.0] {
        let offset = w
            .pulled(vec![Event::PointerMoved(on + dir * way)])
            .unwrap()
            .offset;
        // 40 points ahead of the foot it was grabbed, there the pointer still is.
        let went = (w.seen(foot(offset)) - w.seen(foot(5.0))).dot(dir);
        let grabbed = on + dir * way - w.seen(foot(offset));
        assert!((went - way).abs() < 40.0, "{way}: {went}");
        assert!(grabbed.dot(dir.rot90()).abs() < 0.1, "{grabbed:?}");
        // The point of the line that was under it is what moves, so it is exact there.
        let line = |p: Pos2| {
            (0..4000)
                .map(|i| f64::from(i) * 0.05 - 100.0)
                .min_by(|a, b| {
                    let off = |x: &f64| (w.seen(foot(*x)) - p).length();
                    off(a).total_cmp(&off(b))
                })
        };
        let (from, to) = (line(on).unwrap(), line(on + dir * way).unwrap());
        assert!((offset - 5.0 - (to - from)).abs() < 0.11, "{way}: {offset}");
    }
    w.let_go(on - dir * 200.0);
}

/// Straight along the normal the arrow points down, as it does seen a little from above, and
/// down is then to the user.
#[test]
fn seen_along_the_normal_up_and_down_move_the_plane() {
    let mut w = cut_cube([0.0, -1.0, 0.0], 5.0);
    let mm = w.camera().height / f64::from(SIZE[1]);
    let on = w.seen([0.0, -5.0, 0.0]) + vec2(0.0, 30.0);
    let offset = w.pull_arrow(on, vec2(25.0, 80.0));
    assert!((offset - (5.0 + 80.0 * mm)).abs() < 1e-3, "{offset}");
    let offset = w.pull_arrow(on, vec2(0.0, -60.0));
    assert!((offset - (5.0 + 20.0 * mm)).abs() < 1e-3, "{offset}");
}

/// Ten times finer, and no jump when the key comes or goes on the way.
#[test]
fn shift_pulls_finely() {
    let mut w = cut_cube(X, 5.0);
    let before = w.camera();
    let mm = before.height / f64::from(SIZE[1]);
    let on = w.seen([5.0, -20.0, 0.0]) + vec2(40.0, 0.0);
    w.take_arrow(on);
    w.pulled(vec![Event::PointerMoved(on + vec2(50.0, 0.0))]);
    w.pulled(vec![Event::ModifiersChanged(Modifiers::SHIFT)]);
    assert!((w.offset() - (5.0 + 50.0 * mm)).abs() < 1e-3);
    w.pulled(vec![Event::PointerMoved(on + vec2(90.0, 0.0))]);
    assert!((w.offset() - (5.0 + 54.0 * mm)).abs() < 1e-3);
    w.pulled(vec![Event::ModifiersChanged(Modifiers::NONE)]);
    w.pulled(vec![Event::PointerMoved(on + vec2(80.0, 0.0))]);
    assert!((w.offset() - (5.0 + 44.0 * mm)).abs() < 1e-3);
    w.let_go(on + vec2(80.0, 0.0));

    // Pressed from the start it is the arrow's too, and does not move the model.
    w.pulled(vec![Event::ModifiersChanged(Modifiers::SHIFT)]);
    let from = w.offset();
    let offset = w.pull_arrow(on + vec2(44.0, 0.0), vec2(30.0, 0.0));
    assert!((offset - (from + 3.0 * mm)).abs() < 1e-3);
    assert_eq!(w.camera(), before);
}

#[test]
fn esc_puts_the_plane_back_and_the_rest_of_that_drag_is_nothing() {
    let mut w = cut_cube(X, 5.0);
    let on = w.seen([5.0, -20.0, 0.0]) + vec2(40.0, 0.0);
    w.take_arrow(on);
    w.pulled(vec![Event::PointerMoved(on + vec2(90.0, 0.0))]);
    assert!(w.offset() > 6.0);
    let escape = Event::Key {
        key: egui::Key::Escape,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: Modifiers::NONE,
    };
    let pull = w.pulled(vec![escape]).unwrap();
    assert_eq!((pull.offset, pull.step), (5.0, PullStep::Back));
    let end = on + vec2(10.0, 150.0);
    assert_eq!(w.pulled(vec![Event::PointerMoved(end)]), None);
    assert_eq!(
        w.pulled(vec![press(end, PointerButton::Primary, false)]),
        None
    );
    assert_eq!(w.offset(), 5.0);
    // And the next one counts again.
    assert!(w.pull_arrow(on, vec2(50.0, 0.0)) > 6.0);
}

/// The arrow is in front of the model: over it nothing is hovered, a click on it selects nothing
/// and moves nothing, not even the plane. Right beside it the model is there again.
#[test]
fn the_arrow_comes_before_the_model() {
    let mut w = cut_cube(X, 5.0);
    let foot = w.seen([5.0, -20.0, 0.0]);
    for at in [
        vec2(0.0, 0.0),
        vec2(40.0, 0.0),
        vec2(60.0, 20.0),
        vec2(82.0, -8.0),
    ] {
        w.cursor = egui::CursorIcon::Default;
        assert_eq!(w.frame(vec![Event::PointerMoved(foot + at)]).hover, None);
        assert_eq!(w.cursor, egui::CursorIcon::ResizeHorizontal, "{at:?}");
        let out = w.click(foot + at);
        assert_eq!(out.click, None);
        assert_eq!(out.pull.map(|p| p.offset), Some(5.0));
        // So fast that press and release come together.
        let fast = [true, false].map(|down| press(foot + at, PointerButton::Primary, down));
        let out = w.frame(fast.into());
        assert_eq!((out.click, out.camera_moved), (None, false));
        w.settle();
    }
    for at in [vec2(40.0, 30.0), vec2(-30.0, 0.0), vec2(40.0, -30.0)] {
        let place = foot + at - vec2(60.0, 0.0) * f32::from(u8::from(at.x > 0.0));
        let out = w.click(place);
        assert!(out.click.unwrap().hit.is_some(), "{at:?}");
        assert_eq!(out.pull, None);
    }
    // Without a cut there is no arrow.
    w.look.section = None;
    w.settle();
    assert!(w.click(foot - vec2(5.0, 0.0)).click.unwrap().hit.is_some());
}

/// The other buttons do on the arrow what they do everywhere, and turning the model the arrow
/// stays at its point of it.
#[test]
fn the_model_turns_with_the_arrow_on_it() {
    let mut w = cut_cube(X, 5.0);
    let on = w.seen([5.0, -20.0, 0.0]) + vec2(40.0, 0.0);
    let out = w.drag(PointerButton::Secondary, on, vec2(-120.0, 50.0));
    assert!(out.camera_moved && out.pull.is_none());
    let foot = w.seen([5.0, -20.0, 0.0]);
    let dir = (w.seen([6.0, -20.0, 0.0]) - foot).normalized();
    assert!(w.pull_arrow(foot + dir * 30.0, dir * 60.0) > 6.0);
    // On a Mac Ctrl makes the left button the right one, also here.
    w.ctx.set_os(egui::os::OperatingSystem::Mac);
    let offset = w.offset();
    let on = w.seen([offset, -20.0, 0.0]) + dir * 30.0;
    let before = back(&w.camera());
    w.frame(vec![Event::PointerMoved(on)]);
    for pressed in [true, false] {
        let out = w.frame(vec![Event::PointerButton {
            pos: on
                + if pressed {
                    vec2(0.0, 0.0)
                } else {
                    vec2(40.0, 9.0)
                },
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::CTRL,
        }]);
        assert_eq!(out.pull, None);
        w.frame(vec![Event::PointerMoved(on + vec2(40.0, 9.0))]);
    }
    assert_ne!(back(&w.camera()), before);
}

/// Out of the model, out of the picture: the arrow waits at the edge and brings the plane back.
#[test]
fn the_arrow_stays_within_reach() {
    let mut w = cut_cube(X, 5.0);
    let on = w.seen([5.0, -20.0, 0.0]) + vec2(40.0, 0.0);
    let offset = w.pull_arrow(on, vec2(1500.0, 0.0));
    let foot = w.seen([offset, -20.0, 0.0]);
    assert!(offset > 40.0 && foot.x > SIZE[0], "{offset} {foot}");
    w.settle();
    // All of it is in the picture: the tip at the right edge.
    let on = pos2(SIZE[0] - 40.0, foot.y);
    assert!(w.pull_arrow(on, vec2(-400.0, 0.0)) < offset - 10.0);

    // Zoomed in on something else, and from the other side.
    for eye in [[0.0, -100.0, 0.0], [70.0, 70.0, 60.0]] {
        let mut w = cut_cube(X, 5.0);
        let c = w.camera();
        w.view.set_camera(Camera {
            eye: std::array::from_fn(|k| eye[k] + [300.0, 20.0, 300.0][k]),
            target: [300.0, 20.0, 300.0],
            ..c
        });
        w.settle();
        let mut found = 0;
        for x in (0..80).map(|i| i as f32 * 10.0) {
            for y in (0..60).map(|i| i as f32 * 10.0) {
                w.cursor = egui::CursorIcon::Default;
                w.frame(vec![Event::PointerMoved(pos2(x, y))]);
                let cube = x > 660.0 && y < 140.0;
                found += usize::from(!cube && w.cursor != egui::CursorIcon::Default);
            }
        }
        assert!(found > 20, "{eye:?}: {found}");
    }
}

/// One finger takes the arrow without having been over it before, and a second one that touches
/// the screen meanwhile moves nothing.
#[test]
fn a_finger_pulls_the_arrow() {
    let mut w = cut_cube(X, 5.0);
    let before = w.camera();
    let touch = |finger: u64, phase, pos: Pos2| Event::Touch {
        device_id: egui::TouchDeviceId(0),
        id: egui::TouchId(finger),
        phase,
        pos,
        force: None,
    };
    let on = w.seen([5.0, -20.0, 0.0]) + vec2(40.0, 12.0);
    w.pulled(vec![
        touch(0, egui::TouchPhase::Start, on),
        Event::PointerMoved(on),
        press(on, PointerButton::Primary, true),
    ]);
    w.pulled(vec![touch(1, egui::TouchPhase::Start, MIDDLE)]);
    for i in 1..=5 {
        let at = on + vec2(12.0, 4.0) * i as f32;
        w.pulled(vec![
            touch(0, egui::TouchPhase::Move, at),
            Event::PointerMoved(at),
            touch(
                1,
                egui::TouchPhase::Move,
                MIDDLE - vec2(0.0, 9.0) * i as f32,
            ),
        ]);
    }
    let end = on + vec2(60.0, 20.0);
    w.pulled(vec![
        touch(0, egui::TouchPhase::End, end),
        press(end, PointerButton::Primary, false),
        Event::PointerGone,
    ]);
    let mm = before.height / f64::from(SIZE[1]);
    assert!(
        (w.offset() - (5.0 + 60.0 * mm)).abs() < 1e-3,
        "{}",
        w.offset()
    );
    assert_eq!(w.camera(), before);
}

/// A wheel turned while the arrow is held does nothing, and a plane the agent sets meanwhile is
/// not dragged along.
#[test]
fn nothing_gets_into_the_way_of_a_pull() {
    let mut w = cut_cube(X, 5.0);
    let before = w.camera();
    let on = w.seen([5.0, -20.0, 0.0]) + vec2(40.0, 0.0);
    w.take_arrow(on);
    w.pulled(vec![
        Event::PointerMoved(on + vec2(30.0, 0.0)),
        wheel(vec2(0.0, 2.0), Modifiers::NONE),
    ]);
    w.pulled(vec![fingers(vec2(0.0, 30.0), Modifiers::NONE)]);
    assert_eq!(w.camera(), before);

    let agents = SectionPlane {
        normal: [0.0, 0.0, 1.0],
        offset: 3.0,
    };
    w.look.section = Some(agents);
    w.look.arrow.as_mut().unwrap().cut = 2;
    for at in [60.0, 90.0] {
        assert_eq!(
            w.pulled(vec![Event::PointerMoved(on + vec2(at, 0.0))]),
            None
        );
    }
    let up = press(on + vec2(90.0, 0.0), PointerButton::Primary, false);
    assert_eq!(w.pulled(vec![up]), None);
    assert_eq!(w.look.section, Some(agents));
}

/// A body of the build that runs can be seen but not picked, and neither can what is behind it.
/// Beside it everything is as before, and the camera does not notice.
// Value: protects=picks and measurements are of a complete build; fails_when=a click on an early
// body picks it, or goes through it to an old one, or the camera moves when one comes.
#[test]
fn an_early_body_is_not_picked_and_hides_what_is_behind() {
    let mut w = Window::new();
    let mut b = demo::Builder::default();
    b.block("left", [-30.0, -5.0, 0.0], [-10.0, 5.0, 20.0]);
    b.block("right", [10.0, -5.0, 0.0], [30.0, 5.0, 20.0]);
    b.block("behind", [-40.0, 20.0, -10.0], [40.0, 25.0, 30.0]);
    w.view.set_scene(Arc::new(demo::in_bodies(b.finish(""))));
    w.view.look_from(NamedView::Front, &[], &Look::default());
    w.settle();
    let camera = w.camera();
    let at = |x: f64, z: f64| {
        let px = f64::from(SIZE[1]) / camera.height;
        MIDDLE
            + vec2(
                ((x - camera.target[0]) * px) as f32,
                ((camera.target[2] - z) * px) as f32,
            )
    };
    let (left, right, above) = (at(-20.0, 10.0), at(20.0, 10.0), at(-20.0, 17.0));
    let node = |out: ViewportOutput| out.click.map(|c| c.hit.map(|h| h.node));
    assert_eq!(node(w.click(left)), Some(Some(0)));

    // It is lower now, so above it one sees and picks what is behind.
    let mut b = demo::Builder::default();
    b.block("left", [-30.0, -5.0, 0.0], [-10.0, 5.0, 15.0]);
    w.view.set_early(Some(EarlyBodies {
        scene: Arc::new(demo::in_bodies(b.finish(""))),
        instead_of: vec![Some(0)],
    }));
    let out = w.click(left);
    assert_eq!(
        (out.early, out.click, out.hover),
        (Some((0, true)), None, None)
    );
    let out = w.frame(vec![]);
    assert_eq!((out.early, out.hover), (Some((0, false)), None));
    assert_eq!(node(w.click(right)), Some(Some(1)));
    assert_eq!(node(w.click(above)), Some(Some(2)));

    // The same for the points one measures from.
    w.look.pointing = Some(Pointing {
        aim: Aim {
            snaps: Snaps::of(&[datum_view_proto::SnapKind::Face]),
            from: None,
            line: None,
            plane: Plane::facing([0.0, 0.0, 1.0], [0.0; 3]),
        },
        shape: Default::default(),
        points: vec![],
        sure: true,
        lifting: false,
    });
    let out = w.click(left);
    assert_eq!(
        (out.early, out.spot, out.click),
        (Some((0, true)), None, None)
    );
    assert!(w.click(right).click.unwrap().spot.is_some());
    w.look.pointing = None;

    w.view.set_early(None);
    assert_eq!(node(w.click(left)), Some(Some(0)));
    assert_eq!(w.camera(), camera);
}
