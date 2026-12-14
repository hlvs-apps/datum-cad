//! What the pointer does to the 3D view. No graphics device is needed for that.

#[path = "../examples/viewport/demo.rs"]
mod demo;

use std::sync::Arc;

use datum_view::buttons::Buttons;
use datum_view::scroll::Scrolling;
use datum_view::viewport::{Look, Marked, Snap, Viewport, ViewportOutput};
use datum_view_proto::{Camera, NamedView, Scene};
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
    /// So much of the window's lower end is taken by something else.
    below: f32,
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
            below: 0.0,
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
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, SIZE.into())),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let mut out = ViewportOutput::default();
        let mut full = self.ctx.run_ui(input, |ui| {
            let mut rect = ui.max_rect();
            rect.max.y -= self.below;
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

#[test]
fn a_right_drag_turns_around_the_grabbed_point() {
    let mut w = Window::with_cube();
    let at = pos2(330.0, 260.0);
    let grabbed = w.frame(vec![Event::PointerMoved(at)]).hover.unwrap().point;
    let before = w.camera();
    let out = w.drag(PointerButton::Secondary, at, vec2(60.0, 40.0));
    assert!(out.camera_moved && out.click.is_none());
    assert_eq!(w.cursor, egui::CursorIcon::Grabbing);
    let after = w.camera();
    assert_ne!(back(&before), back(&after));
    assert_eq!(before.height, after.height);
    // The same point is still at the same pixel.
    let out = w.frame(vec![Event::PointerMoved(at)]);
    let now = out.hover.unwrap().point;
    for k in 0..3 {
        assert!((grabbed[k] - now[k]).abs() < 1e-3, "{grabbed:?} {now:?}");
    }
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
    w.look.covered = 200.0;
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
