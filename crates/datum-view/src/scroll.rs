//! What scrolling does to the 3D view. This is the one place that tells two fingers on a
//! touchpad from the wheel of a mouse.
//!
//! ```text
//! browser: wheel event ─► Reader ─► source ─┐
//! winit: lines or points, on a Mac a source ┴─► Gestures ─► Step ─► the 3D view
//! ```
//!
//! | | two fingers | wheel |
//! |---|---|---|
//! | alone | move | zoom |
//! | with Shift | turn | move |
//! | with Ctrl or ⌘ | zoom | zoom |
//! | pinch | zoom | |
//!
//! # Telling them apart
//!
//! Both are the same `wheel` event, and no browser says which it was. But they fill it in
//! differently (read from the sources of Chromium, WebKit and Gecko, December 2026):
//!
//! | | `deltaY` of one event | `wheelDeltaY` |
//! |---|---|---|
//! | Mac touchpad, Magic Mouse; every browser | whole points: 1, 2, 5, 40 | −3 × `deltaY` |
//! | Mac wheel, Safari | 4.000244, faster turns more | −3 × `deltaY` |
//! | Mac wheel, Chrome | 4.000244, faster turns more | −120 per notch |
//! | Windows wheel, Chrome and Edge | 100 per notch, or as set in Windows | −120 per notch |
//! | Linux wheel, Chrome | 120 per notch | −`deltaY` |
//! | Windows and Linux touchpad, Chrome | anything | −`deltaY` |
//! | wheel, Firefox, every system | in lines (`deltaMode` 1) | |
//! | touchpad, Firefox | in pixels | −3 × `deltaY` |
//!
//! The odd 4.000244 is a tenth of a line of 40 pixels in macOS' fixed-point numbers, 6554 /
//! 65536. And only fingers move both ways at once.
//!
//! The first event decides for the whole gesture, until [`PAUSE`] without one: a gesture must
//! not move first and then zoom. If it fits both, it is what was used last.
//!
//! Some devices cannot be told apart. A Magic Mouse is a touchpad to macOS, and so is a mouse
//! whose driver scrolls smoothly. An old Windows touchpad without a precision driver says it
//! is a wheel. For them there is the choice in the View menu, [`Scrolling`].
//!
//! # Momentum
//!
//! macOS goes on sending events after the fingers are lifted, slower and slower. Those carry
//! the movement on, but they never begin one: whatever stops a gesture (a click, a key, a
//! pinch, the camera sent somewhere) stops them for good, and the next movement needs fingers.
//! Chrome says which events are momentum, from version 151 on. For Safari and Firefox we go by
//! the speed: momentum only ever gets slower.
//!
//! # A button held
//!
//! Two fingers pressed and dragged are a drag with the right button, and macOS may send scroll
//! events along with it and momentum after it. None of them count: scrolling that began while a
//! button was down, or right after two fingers let go of it, does nothing to its end.
//!
//! # Pinching
//!
//! Chrome and Firefox send a `wheel` event with a Ctrl key that nobody presses, and `deltaY` =
//! −100 ln(scale). Safari has gesture events with the scale. eframe makes an
//! [`Event::Zoom`] of both, with the scale of the fingers, so [`Reader`] never sees them.

use egui::{Event, MouseWheelSource, MouseWheelUnit, PointerButton, Vec2};

/// So many seconds without an event end a gesture. Fingers and momentum leave gaps of up to
/// 0.07 s.
pub const PAUSE: f64 = 0.15;

/// Frames can be slower than [`PAUSE`], and then all events of that time come together. A
/// gesture that had an event in this frame and one so many seconds ago still goes on.
const SLOW_FRAME: f64 = 1.0;

/// What neither sped up nor turned back for so many seconds is taken for momentum. Fingers that
/// move evenly look the same, but it matters only after something stopped the gesture, and then
/// they begin a new one as soon as they move a little faster.
const COASTING: f64 = 0.04;

/// Points per line of a wheel that counts in lines.
const LINE: f32 = 40.0;

/// What the user says they scroll with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Scrolling {
    #[default]
    Auto,
    Touchpad,
    Mouse,
}

/// A browser's `wheel` event, as far as it helps to tell what sent it.
#[derive(Clone, Copy, Debug)]
pub struct Wheel {
    /// `timeStamp`, in seconds.
    pub time: f64,
    /// `deltaMode` is not pixels. Ask the event for it before its deltas: if one does not,
    /// Firefox gives pixels for a wheel too.
    pub lines: bool,
    /// `deltaX` and `deltaY`.
    pub delta: [f64; 2],
    /// `wheelDeltaX` and `wheelDeltaY`.
    pub wheel_delta: [f64; 2],
    /// `momentum`, where the browser has it.
    pub momentum: Option<bool>,
}

impl Wheel {
    fn size(&self) -> f64 {
        self.delta[0].hypot(self.delta[1])
    }

    /// Whether a touchpad sent it; `None` if both could have.
    fn touchpad(&self) -> Option<bool> {
        if self.lines {
            return Some(false);
        }
        let [x, y] = self.delta.map(f64::abs);
        if self.momentum == Some(true) || (x > 0.0 && y > 0.0) {
            return Some(true);
        }
        let (d, w) = (x.max(y), self.wheel_delta.iter().sum::<f64>().abs());
        // `wheelDelta` is cut to a whole number.
        let times = |k: f64| (w - k * d).abs() <= 1.0;
        let whole = |x: f64| (x - x.round()).abs() < 1e-4;
        if times(3.0) {
            // With the page zoomed, Chrome's whole points are no longer whole. But they are
            // halves and quarters then, or no fixed-point numbers of macOS.
            return Some(whole(8.0 * d) || !whole(d * 65536.0 / 40.0));
        }
        if times(1.0) {
            return match d {
                // Fingers start slowly.
                d if d >= 50.0 => Some(false),
                // Wheels that turn finer than by notches count in parts of 120.
                d if whole(d / 15.0) => None,
                _ => Some(true),
            };
        }
        Some(false)
    }
}

/// Says of each `wheel` event what sent it, as egui does natively on a Mac.
#[derive(Debug, Default)]
pub struct Reader {
    /// This gesture is from a touchpad.
    touchpad: bool,
    /// What a gesture is from that could be from either.
    known: bool,
    last: Option<Before>,
    /// When there were surely fingers.
    felt: f64,
}

#[derive(Clone, Copy, Debug)]
struct Before {
    time: f64,
    delta: [f64; 2],
    size: f64,
    /// Per second.
    speed: f64,
}

impl Reader {
    pub fn source(&mut self, e: &Wheel) -> MouseWheelSource {
        let size = e.size();
        if size == 0.0 {
            // Fingers were put down or lifted. Nothing scrolls.
            return MouseWheelSource::Unknown;
        }
        let before = self.last.filter(|b| e.time - b.time < PAUSE);
        let told = e.touchpad();
        if before.is_none() {
            self.touchpad = told.unwrap_or(self.known);
            self.known = self.touchpad;
        } else if told == Some(true) {
            // Too late for this gesture, but not for the next.
            self.known = true;
        }

        // Browsers join events when the page is slow, so a larger step alone is no sign, and
        // their clocks are coarse, so a higher speed alone is none either.
        let passed = before.map_or(1.0 / 60.0, |b| (e.time - b.time).max(1e-3));
        let speed = size / passed;
        let fingers = before.is_none_or(|b| {
            let back = e.delta[0] * b.delta[0] + e.delta[1] * b.delta[1] < 0.0;
            back || (size > 1.25 * b.size + 1.0 && speed > 1.25 * b.speed)
        });
        if fingers {
            self.felt = e.time;
        }
        self.last = Some(Before {
            time: e.time,
            delta: e.delta,
            size,
            speed,
        });

        let coasting = e.momentum.unwrap_or(e.time - self.felt > COASTING);
        match (self.touchpad, coasting) {
            (false, _) => MouseWheelSource::Wheel,
            (true, false) => MouseWheelSource::Trackpad,
            (true, true) => MouseWheelSource::Momentum,
        }
    }
}

/// What a gesture does, from its first event to its last.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Act {
    Move,
    Turn,
    /// By scrolling: egui's `zoom_delta` and `smooth_scroll_delta` say how far, which spread a
    /// notch of a wheel over some frames.
    Zoom,
    Pinch,
}

/// What the events of one frame ask for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// `None` also for a gesture that began outside the view or with a button held. What a
    /// wheel did is still given after its last event, while egui spreads it.
    pub act: Option<Act>,
    /// The gesture began in this frame.
    pub fresh: bool,
    /// Points to move or turn by.
    pub by: Vec2,
    /// Factor of a pinch.
    pub pinch: f32,
}

/// Makes gestures of egui's scroll and zoom events.
#[derive(Debug, Default)]
pub struct Gestures {
    live: Option<Live>,
    act: Option<Act>,
    /// A button was down at the end of the last frame.
    down: bool,
    /// When the right button was last let go.
    let_go: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
struct Live {
    touchpad: bool,
    pinch: bool,
    shift: bool,
    command: bool,
    /// Its last event was momentum.
    coasting: bool,
    /// Time of its last event.
    last: f64,
}

impl Gestures {
    /// `events` are all of the frame, `over` is whether the pointer is over the view, `down`
    /// whether a button is held, and `page` is the view's height in points.
    pub fn step(
        &mut self,
        events: &[Event],
        now: f64,
        scrolling: Scrolling,
        over: bool,
        down: bool,
        page: f32,
    ) -> Step {
        self.rest(events, now);
        // As of the event at hand.
        let mut held = std::mem::replace(&mut self.down, down);
        let mut step = Step {
            act: None,
            fresh: false,
            by: Vec2::ZERO,
            pinch: 1.0,
        };
        for event in events {
            match event {
                Event::PointerButton { pressed: true, .. } => {
                    held = true;
                    self.stop();
                }
                Event::PointerButton { button, .. } => {
                    held = down;
                    if *button == PointerButton::Secondary {
                        self.let_go = Some(now);
                    }
                }
                Event::Key {
                    pressed: true,
                    repeat: false,
                    ..
                } => self.stop(),
                Event::Zoom(factor) => {
                    if !self.live.is_some_and(|l| l.pinch) {
                        let pinch = Live {
                            touchpad: true,
                            pinch: true,
                            shift: false,
                            command: false,
                            coasting: false,
                            last: now,
                        };
                        self.begin(pinch, over && !held, &mut step);
                    }
                    step.pinch *= factor;
                }
                Event::MouseWheel {
                    unit,
                    delta,
                    source,
                    modifiers,
                    ..
                } if *delta != Vec2::ZERO => {
                    let new = Live {
                        touchpad: touchpad(scrolling, *source, *unit),
                        pinch: false,
                        shift: modifiers.shift,
                        command: modifiers.command,
                        coasting: *source == MouseWheelSource::Momentum,
                        last: now,
                    };
                    let pinching = self.live.is_some_and(|l| l.pinch);
                    if pinching && new.touchpad {
                        // The fingers of a pinch move a little as well.
                        continue;
                    }
                    let goes_on = self.live.is_some_and(|l| {
                        // One that does nothing need not pause before the next.
                        let again = self.act.is_none() && l.coasting && !new.coasting;
                        l.goes_on(&new) && !again
                    });
                    if !goes_on {
                        if new.coasting {
                            self.stop();
                            continue;
                        }
                        // Safari and Firefox do not say that this is only momentum.
                        let after = self.let_go.is_some_and(|t| now - t < PAUSE);
                        let counts = over && !held && !(after && new.touchpad);
                        self.begin(new, counts, &mut step);
                    }
                    if let Some(live) = &mut self.live {
                        live.coasting = new.coasting;
                    }
                    step.by += match unit {
                        MouseWheelUnit::Point => *delta,
                        MouseWheelUnit::Line => *delta * LINE,
                        MouseWheelUnit::Page => *delta * page,
                    };
                }
                _ => continue,
            }
            if let Some(live) = &mut self.live {
                live.last = now;
            }
        }
        step.act = self.act;
        step
    }

    /// Whatever is going on ends here, with its momentum.
    pub fn stop(&mut self) {
        self.live = None;
        self.act = None;
    }

    /// Whether a gesture is going on, also outside the view.
    pub fn live(&self) -> bool {
        self.live.is_some()
    }

    /// Whether fingers on a touchpad have hold of the view.
    pub fn touching(&self) -> bool {
        self.act.is_some() && self.live.is_some_and(|l| l.touchpad)
    }

    fn begin(&mut self, live: Live, over: bool, step: &mut Step) {
        self.act = over.then(|| live.act());
        self.live = Some(live);
        step.fresh = true;
        step.by = Vec2::ZERO;
        step.pinch = 1.0;
    }

    /// Ends a gesture that had no event for a while.
    fn rest(&mut self, events: &[Event], now: f64) {
        let Some(live) = self.live else {
            return;
        };
        let more = events.iter().any(|e| match e {
            Event::Zoom(_) => live.pinch,
            Event::MouseWheel { .. } => !live.pinch,
            _ => false,
        });
        if now - live.last > if more { SLOW_FRAME } else { PAUSE } {
            self.live = None;
        }
    }
}

impl Live {
    fn act(&self) -> Act {
        match self {
            Live { pinch: true, .. } => Act::Pinch,
            Live { command: true, .. } => Act::Zoom,
            Live {
                touchpad, shift, ..
            } => match (touchpad, shift) {
                (true, false) | (false, true) => Act::Move,
                (true, true) => Act::Turn,
                (false, false) => Act::Zoom,
            },
        }
    }

    /// Whether an event that would begin `new` still belongs to this gesture. A key let go
    /// changes nothing, or momentum would; one more key held is something new.
    fn goes_on(&self, new: &Live) -> bool {
        self.touchpad == new.touchpad
            && self.pinch == new.pinch
            && self.shift >= new.shift
            && self.command >= new.command
    }
}

fn touchpad(scrolling: Scrolling, source: MouseWheelSource, unit: MouseWheelUnit) -> bool {
    match (scrolling, source) {
        (Scrolling::Touchpad, _) => true,
        (Scrolling::Mouse, _) => false,
        (Scrolling::Auto, MouseWheelSource::Trackpad | MouseWheelSource::Momentum) => true,
        (Scrolling::Auto, MouseWheelSource::Wheel) => false,
        // Natively: winit gives a wheel in lines and fingers in pixels, where it knows.
        (Scrolling::Auto, MouseWheelSource::Unknown) => unit == MouseWheelUnit::Point,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{vec2, Key, Modifiers, TouchPhase};
    use Act::{Move, Pinch, Turn, Zoom};

    /// One event of a recording: milliseconds since the one before, and what it says.
    #[derive(Clone, Copy)]
    enum Sent {
        /// `deltaX`, `deltaY`, `wheelDeltaX`, `wheelDeltaY`.
        Pixels(f64, [f64; 4]),
        /// `deltaY`.
        Lines(f64, f64),
        /// Scale against the event before.
        Pinch(f64, f64),
        Press(f64),
        /// A button, or the touchpad pressed: down or up.
        Button(f64, bool),
    }
    use Sent::{Button, Lines, Pixels, Press};

    /// The view at the far end of a browser.
    struct Page {
        reader: Reader,
        gestures: Gestures,
        scrolling: Scrolling,
        keys: Modifiers,
        down: bool,
        time: f64,
        /// What the browser says of momentum.
        momentum: Option<bool>,
        moved: Vec2,
        pinched: f32,
    }

    impl Page {
        fn new() -> Page {
            Page {
                reader: Reader::default(),
                gestures: Gestures::default(),
                scrolling: Scrolling::Auto,
                keys: Modifiers::NONE,
                down: false,
                time: 100.0,
                momentum: None,
                moved: Vec2::ZERO,
                pinched: 1.0,
            }
        }

        fn send(&mut self, sent: Sent) -> Option<Act> {
            let (Pixels(after, _)
            | Lines(after, _)
            | Sent::Pinch(after, _)
            | Press(after)
            | Button(after, _)) = sent;
            self.time += after / 1000.0;
            if after / 1000.0 > PAUSE {
                // The view asks for a frame when a gesture may be over.
                let before = self.time - 0.001;
                self.gestures
                    .step(&[], before, self.scrolling, true, self.down, 600.0);
            }
            let mut wheel = |unit, delta: [f64; 2], wheel_delta| {
                let source = self.reader.source(&Wheel {
                    time: self.time,
                    lines: unit == MouseWheelUnit::Line,
                    delta,
                    wheel_delta,
                    momentum: self.momentum,
                });
                Event::MouseWheel {
                    unit,
                    delta: -vec2(delta[0] as f32, delta[1] as f32),
                    phase: TouchPhase::Move,
                    source,
                    modifiers: self.keys,
                }
            };
            let event = match sent {
                Pixels(_, [x, y, wx, wy]) => wheel(MouseWheelUnit::Point, [x, y], [wx, wy]),
                Lines(_, y) => wheel(MouseWheelUnit::Line, [0.0, y], [0.0, -48.0 * y]),
                Sent::Pinch(_, scale) => Event::Zoom(scale as f32),
                Press(_) => Event::Key {
                    key: Key::F,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: self.keys,
                },
                Button(_, pressed) => {
                    self.down = pressed;
                    Event::PointerButton {
                        pos: egui::Pos2::ZERO,
                        button: PointerButton::Secondary,
                        pressed,
                        modifiers: self.keys,
                    }
                }
            };
            let step =
                self.gestures
                    .step(&[event], self.time, self.scrolling, true, self.down, 600.0);
            if matches!(step.act, Some(Move | Turn)) {
                self.moved += step.by;
            }
            self.pinched *= step.pinch;
            step.act
        }

        /// All that the events did, without repeats.
        fn play(&mut self, sent: &[Sent]) -> Vec<Option<Act>> {
            let mut acts: Vec<_> = sent.iter().map(|s| self.send(*s)).collect();
            acts.dedup();
            acts
        }
    }

    /// A Mac touchpad, every event so many milliseconds after the one before.
    fn mac(every: f64, deltas: &[(f64, f64)]) -> Vec<Sent> {
        deltas
            .iter()
            .map(|(x, y)| Pixels(every, [*x, *y, -3.0 * x, -3.0 * y]))
            .collect()
    }

    fn down(deltas: &[f64]) -> Vec<(f64, f64)> {
        deltas.iter().map(|y| (0.0, *y)).collect()
    }

    const FINGERS: [f64; 10] = [
        -1.0, -3.0, -8.0, -17.0, -29.0, -41.0, -38.0, -46.0, -52.0, -49.0,
    ];
    const COASTS: [f64; 22] = [
        -47.0, -45.0, -42.0, -39.0, -36.0, -33.0, -30.0, -27.0, -24.0, -21.0, -18.0, -15.0, -12.0,
        -9.0, -7.0, -5.0, -4.0, -3.0, -2.0, -2.0, -1.0, -1.0,
    ];

    #[test]
    fn two_fingers_on_a_mac_move_the_model_as_far_as_they_go() {
        let slow = [1.0, 1.0, 2.0, 1.0, 1.0, 3.0, 2.0, 1.0];
        let diagonal = [
            (0.0, -1.0),
            (-2.0, -3.0),
            (-7.0, -9.0),
            (-15.0, -16.0),
            (-9.0, 0.0),
        ];
        for (name, deltas, sum) in [
            ("slow", down(&slow), vec2(0.0, -12.0)),
            ("fast", down(&FINGERS), vec2(0.0, 284.0)),
            ("diagonal", diagonal.to_vec(), vec2(33.0, 29.0)),
        ] {
            for every in [8.0, 16.7, 60.0] {
                let mut page = Page::new();
                assert_eq!(page.play(&mac(every, &deltas)), [Some(Move)], "{name}");
                assert_eq!(page.moved, sum, "{name}");
            }
        }
    }

    /// Chrome divides by the zoom of the page, and cuts `wheelDelta` to whole numbers.
    #[test]
    fn a_zoomed_page_changes_nothing() {
        for zoom in [0.67, 0.9, 1.1, 1.25, 1.5, 2.0] {
            let zoomed = |s: &Sent| match s {
                Pixels(after, [x, y, wx, wy]) => {
                    let w = [wx / zoom, wy / zoom].map(f64::trunc);
                    Pixels(*after, [x / zoom, y / zoom, w[0], w[1]])
                }
                other => *other,
            };
            for (sent, act) in [
                (mac(16.7, &down(&FINGERS)), Move),
                (vec![Pixels(0.0, [0.0, 4.000244140625, 0.0, -120.0])], Zoom),
                (vec![Pixels(0.0, [0.0, 100.0, 0.0, -120.0])], Zoom),
                (vec![Pixels(0.0, [0.0, 120.0, 0.0, -120.0])], Zoom),
            ] {
                let sent: Vec<_> = sent.iter().map(zoomed).collect();
                assert_eq!(Page::new().play(&sent), [Some(act)], "at {zoom}");
            }
        }
    }

    #[test]
    fn a_mouse_wheel_zooms_in_every_browser() {
        let notch = 4.000244140625;
        let wheels: [(&str, Vec<Sent>); 9] = [
            (
                "Chrome on a Mac, faster and faster",
                vec![
                    Pixels(0.0, [0.0, notch, 0.0, -120.0]),
                    Pixels(90.0, [0.0, 3.0 * notch, 0.0, -120.0]),
                    Pixels(30.0, [0.0, 88.2049560546875, 0.0, -360.0]),
                    // By chance exactly what a touchpad sends.
                    Pixels(16.0, [0.0, 40.0, 0.0, -120.0]),
                ],
            ),
            (
                "Safari",
                vec![
                    Pixels(0.0, [0.0, -notch, 0.0, 12.0]),
                    Pixels(70.0, [0.0, -5.0 * notch, 0.0, 60.0]),
                ],
            ),
            ("Firefox", vec![Lines(0.0, 1.0), Lines(80.0, 3.0)]),
            (
                "Chrome on Windows",
                vec![
                    Pixels(0.0, [0.0, 100.0, 0.0, -120.0]),
                    Pixels(40.0, [0.0, 200.0, 0.0, -240.0]),
                ],
            ),
            (
                "Chrome on Windows, one line per notch",
                vec![Pixels(0.0, [0.0, 33.333_333, 0.0, -120.0])],
            ),
            (
                "Chrome on Linux",
                vec![
                    Pixels(0.0, [0.0, 120.0, 0.0, -120.0]),
                    Pixels(50.0, [0.0, -120.0, 0.0, 120.0]),
                ],
            ),
            (
                "a fine wheel on Windows",
                vec![Pixels(0.0, [0.0, 12.5, 0.0, -15.0]); 5],
            ),
            (
                "a fine wheel on Linux",
                vec![Pixels(9.0, [0.0, 15.0, 0.0, -15.0]); 5],
            ),
            ("tilted", vec![Pixels(0.0, [100.0, 0.0, -120.0, 0.0])]),
        ];
        for (name, sent) in wheels {
            assert_eq!(Page::new().play(&sent), [Some(Zoom)], "{name}");
            let mut page = Page::new();
            page.keys = Modifiers::SHIFT;
            assert_eq!(page.play(&sent), [Some(Move)], "{name} with Shift");
        }
    }

    /// With Shift, macOS turns the wheel of a mouse sideways. That is still no touchpad.
    #[test]
    fn shift_and_a_wheel_on_a_mac_move() {
        let notch = 4.000244140625;
        for wheel_delta in [-120.0, -12.0] {
            let mut page = Page::new();
            page.keys = Modifiers::SHIFT;
            let sent = [Pixels(0.0, [notch, 0.0, wheel_delta, 0.0])];
            assert_eq!(page.play(&sent), [Some(Move)]);
        }
    }

    #[test]
    fn touchpads_on_windows_and_linux_move() {
        let mut sent: Vec<_> = [0.8, 3.4, 11.2, 30.0, 75.5, 120.0]
            .map(|d: f64| Pixels(8.0, [0.0, d, 0.0, -d.trunc()]))
            .into();
        assert_eq!(Page::new().play(&sent), [Some(Move)]);
        // In doubt it is what it was before.
        let mut page = Page::new();
        page.play(&sent);
        sent = vec![Pixels(500.0, [0.0, 15.0, 0.0, -15.0])];
        assert_eq!(page.play(&sent), [Some(Move)]);
    }

    #[test]
    fn a_magic_mouse_is_a_touchpad() {
        let sent = mac(11.0, &down(&[1.0, 4.0, 9.0, 14.0, 13.0, 11.0, 8.0, 5.0]));
        assert_eq!(Page::new().play(&sent), [Some(Move)]);
        let mut page = Page::new();
        page.scrolling = Scrolling::Mouse;
        assert_eq!(page.play(&sent), [Some(Zoom)], "unless the user says so");
    }

    #[test]
    fn the_users_word_counts_more_than_the_guess() {
        let mut page = Page::new();
        page.scrolling = Scrolling::Touchpad;
        assert_eq!(page.send(Lines(0.0, 3.0)), Some(Move));
        page.scrolling = Scrolling::Mouse;
        assert_eq!(page.play(&mac(16.0, &down(&FINGERS))), [Some(Zoom)]);
    }

    #[test]
    fn a_pinch_zooms_by_the_scale_of_the_fingers_and_never_moves() {
        let mut page = Page::new();
        let scales = [1.01, 1.03, 1.08, 1.1, 1.05, 1.02];
        let mut sent = Vec::new();
        for s in scales {
            sent.push(Sent::Pinch(16.0, s));
            // The middle between the fingers is never quite still.
            sent.extend(mac(1.0, &[(1.0, -2.0)]));
        }
        assert_eq!(page.play(&sent), [Some(Pinch)]);
        assert!((f64::from(page.pinched) - scales.iter().product::<f64>()).abs() < 1e-4);
        assert_eq!(page.moved, Vec2::ZERO);
        // Afterwards the fingers can move it again.
        assert_eq!(page.play(&mac(200.0, &[(0.0, 1.0)])), [Some(Move)]);
    }

    /// Chrome says what momentum is, the others leave it to us.
    #[test]
    fn momentum_carries_on_until_something_stops_it() {
        for told in [false, true] {
            let mut page = Page::new();
            page.momentum = told.then_some(false);
            page.play(&mac(16.7, &down(&FINGERS)));
            page.momentum = told.then_some(true);
            assert_eq!(page.play(&mac(16.7, &down(&COASTS[..8]))), [Some(Move)]);
            let moved = page.moved;
            assert_eq!(moved.y, 284.0 + 299.0);

            page.send(Press(2.0));
            // The page was busy with the key, so one event stands for three.
            let late = Pixels(50.0, [0.0, -63.0, 0.0, 189.0]);
            assert_eq!(page.send(late), None);
            assert_eq!(page.play(&mac(16.7, &down(&COASTS[11..]))), [None]);
            assert_eq!(page.moved, moved);

            page.momentum = told.then_some(false);
            page.play(&mac(90.0, &down(&FINGERS)));
            assert_eq!(page.gestures.act, Some(Move), "fingers again");
            assert!(page.moved.y > moved.y + 200.0);
        }
    }

    #[test]
    fn nothing_scrolls_while_a_button_is_held_nor_by_the_momentum_after_it() {
        let mut page = Page::new();
        page.play(&mac(16.7, &down(&FINGERS[..4])));
        let moved = page.moved;
        page.send(Button(5.0, true));
        // Faster to the end, so the first of the momentum still looks like fingers.
        assert_eq!(page.play(&mac(16.7, &down(&FINGERS[..6]))), [None]);
        page.send(Button(5.0, false));
        assert_eq!(page.play(&mac(16.7, &down(&COASTS))), [None]);
        assert_eq!(page.moved, moved);
        // The next movement need not wait for a pause.
        page.play(&mac(16.7, &down(&FINGERS)));
        assert_eq!(page.gestures.act, Some(Move));

        // Nothing while it is held, and then momentum after all.
        page.send(Button(5.0, true));
        page.send(Button(400.0, false));
        assert_eq!(page.play(&mac(16.7, &down(&COASTS))), [None]);
        // The wheel of a mouse has no momentum.
        page.send(Button(400.0, true));
        page.send(Button(5.0, false));
        assert_eq!(page.send(Lines(20.0, 1.0)), Some(Zoom));

        page.send(Button(5.0, true));
        assert_eq!(page.send(Sent::Pinch(5.0, 1.1)), None);
    }

    #[test]
    fn a_pinch_ends_the_momentum_too() {
        let mut page = Page::new();
        page.play(&mac(16.7, &down(&FINGERS)));
        page.play(&mac(16.7, &down(&COASTS[..6])));
        let moved = page.moved;
        assert_eq!(page.send(Sent::Pinch(5.0, 1.02)), Some(Pinch));
        page.play(&mac(16.7, &down(&COASTS[6..])));
        assert_eq!(page.moved, moved);
    }

    #[test]
    fn shift_turns_and_letting_go_of_it_does_not_start_to_move() {
        let mut page = Page::new();
        page.keys = Modifiers::SHIFT;
        assert_eq!(page.play(&mac(16.7, &down(&FINGERS))), [Some(Turn)]);
        page.keys = Modifiers::NONE;
        assert_eq!(page.play(&mac(16.7, &down(&COASTS))), [Some(Turn)]);
        assert_eq!(page.play(&mac(400.0, &[(0.0, 1.0)])), [Some(Move)]);
    }

    /// No key turns the momentum of a movement into something else.
    #[test]
    fn a_key_pressed_while_it_coasts_stops_it_and_fingers_heed_it() {
        for (keys, then) in [(Modifiers::SHIFT, Turn), (Modifiers::COMMAND, Zoom)] {
            let mut page = Page::new();
            page.play(&mac(16.7, &down(&FINGERS)));
            page.play(&mac(16.7, &down(&COASTS[..5])));
            page.keys = keys;
            assert_eq!(page.play(&mac(16.7, &down(&COASTS[5..]))), [None]);
            // Fingers on the pad all the time never move evenly.
            page.play(&mac(16.7, &down(&[-2.0, -5.0, -11.0, -13.0])));
            assert_eq!(page.gestures.act, Some(then));
        }
    }

    #[test]
    fn a_gesture_belongs_to_where_it_began() {
        let mut gestures = Gestures::default();
        let scroll = |time, gestures: &mut Gestures, over| {
            let event = Event::MouseWheel {
                unit: MouseWheelUnit::Point,
                delta: vec2(0.0, 9.0),
                phase: TouchPhase::Move,
                source: MouseWheelSource::Trackpad,
                modifiers: Modifiers::NONE,
            };
            gestures.step(&[event], time, Scrolling::Auto, over, false, 600.0)
        };
        assert_eq!(scroll(1.0, &mut gestures, false).act, None);
        assert_eq!(scroll(1.02, &mut gestures, true).act, None);
        // The frame after a pause ends it, a slow one does not.
        assert_eq!(scroll(1.5, &mut gestures, true).act, None);
        let rest = gestures.step(&[], 1.7, Scrolling::Auto, true, false, 600.0);
        assert!(rest.act.is_none() && !gestures.live());
        let step = scroll(1.72, &mut gestures, true);
        assert_eq!((step.act, step.fresh), (Some(Move), true));
    }

    /// Natively there is no browser: winit counts wheels in lines, and on a Mac egui adds the
    /// source.
    #[test]
    fn winit_tells_lines_from_points() {
        use MouseWheelSource as Source;
        for (source, unit, is) in [
            (Source::Unknown, MouseWheelUnit::Line, false),
            (Source::Unknown, MouseWheelUnit::Point, true),
            (Source::Wheel, MouseWheelUnit::Line, false),
            (Source::Trackpad, MouseWheelUnit::Point, true),
        ] {
            assert_eq!(touchpad(Scrolling::Auto, source, unit), is, "{source:?}");
        }
    }
}
