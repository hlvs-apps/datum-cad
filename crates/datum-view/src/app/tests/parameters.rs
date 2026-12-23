//! The parameter panel against a server that owns the pins.

use super::*;

pub fn params() -> Params {
    let row = |name: &str, value: f64| ParamRow {
        name: name.into(),
        group: None,
        source: None,
        doc: None,
        dimension: "Length".into(),
        unit: "mm".into(),
        value: Some(value),
        own: Some(value),
        pin: None,
        formula: None,
        range: None,
        error: None,
        since: 1,
    };
    Params {
        heard: 0,
        of: ParamsOf::Function {
            function: "kopf".into(),
            output: "kopf_configured.datum".into(),
        },
        rows: vec![
            ParamRow {
                doc: Some("How wide the head plate is, outside.".into()),
                pin: Some("120mm".into()),
                range: Some([80.0, 200.0]),
                own: Some(100.0),
                source: Some(SourceRef {
                    file: "kopf.datum".into(),
                    line: 12,
                    column: 24,
                    excerpt: "100mm".into(),
                    ..Default::default()
                }),
                ..row("width", 120.0)
            },
            ParamRow {
                doc: Some("Room for the M6 screws.".into()),
                ..row("bore_d", 6.0)
            },
            ParamRow {
                formula: Some("(width - 2 * margin) / (bores - 1)".into()),
                ..row("pitch", 30.0)
            },
            ParamRow {
                dimension: "Count".into(),
                unit: String::new(),
                range: Some([2.0, 8.0]),
                ..row("bores", 4.0)
            },
            ParamRow {
                dimension: "Angle".into(),
                unit: "deg".into(),
                error: Some("the draft must be between 0° and 10°".into()),
                ..row("draft", 2.0)
            },
        ],
    }
}

fn rig() -> Rig {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(params());
    let mut rig = Rig::new(server);
    rig.click("Parameters (1 set)");
    rig
}

/// Type `value` into the field of `name`.
fn set(rig: &mut Rig, name: &str, value: f64) {
    let field = rig
        .h
        .get_by_role_and_label(egui::accesskit::Role::SpinButton, name);
    field.set_value_accesskit(value);
    rig.settle();
}

fn pins(list: &[(&str, &str)]) -> std::collections::BTreeMap<String, String> {
    list.iter()
        .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
        .collect()
}

/// The server takes the pins of the last request, as a real one does.
fn confirm(rig: &mut Rig) {
    let mut p = rig.server.get().params.clone().unwrap();
    let pins = rig.server.get().pins().last().cloned().unwrap_or_default();
    for r in &mut p.rows {
        r.pin = pins.get(&r.name).cloned();
    }
    rig.server.get().set_params(p);
    rig.settle();
}

#[test]
fn the_tab_is_there_only_when_the_design_has_parameters() {
    let rig = Rig::ready();
    assert!(!rig.says("Parameters"));
}

#[test]
fn a_row_shows_its_text_its_formula_and_its_error() {
    let rig = rig();
    rig.must_say("kopf()");
    rig.must_say("How wide the head plate is, outside.");
    rig.must_say("follows  (width - 2 * margin) / (bores - 1)");
    rig.must_say("the draft must be between 0° and 10°");
    rig.must_say("values not in the source");
    let save = rig.h.get_by_label("Save");
    assert!(save.accesskit_node().is_disabled());
}

#[test]
fn a_change_pins_the_value_in_its_unit_and_keeps_the_others() {
    let mut rig = rig();
    set(&mut rig, "bore_d", 6.4);
    assert_eq!(
        rig.server.get().pins(),
        [pins(&[("bore_d", "6.4mm"), ("width", "120mm")])]
    );
    rig.must_say("Parameters (2 set)");
    set(&mut rig, "pitch", 25.0);
    assert_eq!(
        rig.server.get().pins().last().unwrap(),
        &pins(&[("bore_d", "6.4mm"), ("pitch", "25mm"), ("width", "120mm")])
    );
    rig.must_say("set by you instead of");
    set(&mut rig, "bores", 5.0);
    let last = rig.server.get().pins().last().cloned().unwrap();
    assert_eq!(last["bores"], "5");
}

#[test]
fn an_answer_to_an_earlier_change_does_not_undo_a_later_one() {
    let mut rig = rig();
    set(&mut rig, "width", 130.0);
    let first = rig.server.get().pins().last().cloned().unwrap();
    set(&mut rig, "width", 140.0);
    let mut p = params();
    p.rows[0].pin = Some(first["width"].clone());
    p.rows[0].value = Some(130.0);
    rig.server.get().set_params_after(p, 1);
    rig.settle();
    let value = |rig: &Rig| {
        let role = egui::accesskit::Role::SpinButton;
        rig.h.get_by_role_and_label(role, "width").value()
    };
    assert_eq!(value(&rig).as_deref(), Some("140.0 mm"));
    confirm(&mut rig);
    assert_eq!(value(&rig).as_deref(), Some("140.0 mm"));
}

#[test]
fn resetting_one_lets_it_follow_again_and_resetting_all_drops_every_pin() {
    let mut rig = rig();
    set(&mut rig, "pitch", 25.0);
    confirm(&mut rig);
    rig.click("Reset pitch");
    assert_eq!(
        rig.server.get().pins().last().unwrap(),
        &pins(&[("width", "120mm")])
    );
    rig.must_say("follows  (width - 2 * margin) / (bores - 1)");
    rig.click("Reset all");
    assert_eq!(rig.server.get().heard.last(), Some(&ClientMsg::ResetParams));
    assert!(!rig.says("values not in the source"));
}

/// From the field straight to the button, as one does on a phone.
#[test]
fn what_was_just_typed_is_saved_too() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    rig.server.get().set_params(p);
    rig.settle();
    let role = egui::accesskit::Role::SpinButton;
    let at = (rig.h.get_by_role_and_label(role, "bore_d").rect()).center();
    rig.mouse_click(at);
    rig.type_over("7.5");
    let save = rig.h.get_by_label("Save").rect().center();
    rig.mouse_click(save);
    let server = rig.server.get();
    let [.., set, last] = &server.heard[..] else {
        panic!("too little was said")
    };
    assert_eq!(last, &ClientMsg::SaveParams);
    let ClientMsg::SetParams { pins, .. } = set else {
        panic!("{set:?}")
    };
    assert_eq!(pins.get("bore_d").map(String::as_str), Some("7.5mm"));
}

#[test]
fn saving_names_the_file_it_wrote() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    rig.server.get().set_params(p);
    rig.settle();
    rig.click("Save");
    assert_eq!(rig.server.get().heard.last(), Some(&ClientMsg::SaveParams));
    rig.server.get().say(ServerMsg::ParamsSaved {
        path: "designs/kopf_configured.datum".into(),
    });
    rig.settle();
    rig.must_say("Saved to designs/kopf_configured.datum");
}

#[test]
fn a_required_argument_without_a_value_blocks_saving_and_says_which() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    p.rows[1].value = None;
    rig.server.get().set_params(p);
    rig.settle();
    rig.must_say("needs a value");
    rig.must_say("Before saving, set bore_d");
    set(&mut rig, "bore_d", 6.0);
    assert!(!rig.says("needs a value"));
}

/// A design whose last build took so long, with its panel open.
fn rig_of(seconds: f64) -> Rig {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(params());
    if let BuildState::Done { seconds: took, .. } = &mut server.build.state {
        *took = seconds;
    }
    let mut rig = Rig::new(server);
    rig.click("Parameters (1 set)");
    rig
}

/// The finger on the slider of `width`, which goes from 80 to 200 mm.
pub(super) struct Finger(egui::Rect);

impl Finger {
    pub fn down(rig: &mut Rig, x: f32) -> Self {
        let finger = Finger(rig.h.get_by_label("width slider").rect());
        rig.h.hover_at(finger.at(x));
        rig.h.drag_at(finger.at(x));
        rig.h.step();
        finger
    }

    fn at(&self, x: f32) -> egui::Pos2 {
        egui::pos2(self.0.min.x + x * self.0.width(), self.0.center().y)
    }

    /// Further, within a single frame.
    pub fn to(&self, rig: &mut Rig, x: f32) {
        rig.h.hover_at(self.at(x));
        rig.h.step();
    }

    pub fn up(&self, rig: &mut Rig, x: f32) {
        rig.h.drop_at(self.at(x));
        rig.settle();
    }
}

fn width(pins: &std::collections::BTreeMap<String, String>) -> f64 {
    pins["width"].strip_suffix("mm").unwrap().parse().unwrap()
}

/// What the field says.
fn field(rig: &Rig, name: &str) -> String {
    let role = egui::accesskit::Role::SpinButton;
    let field = rig.h.get_by_role_and_label(role, name);
    field.value().unwrap_or_default()
}

/// The server takes the last pins and starts to build them.
pub(super) fn started(rig: &mut Rig) {
    rig.server.get().tuning();
    confirm(rig);
}

pub(super) fn frames(rig: &mut Rig, n: usize) {
    for _ in 0..n {
        rig.h.step();
    }
}

// Value: protects=a slow design is built when the user lets go, not at every step of the slider;
// fails_when=the time of the last builds is not looked at; why_new=the quick case is live now;
// seam=FakeServer; no_claim=what the server does with it (serve/tests/params.rs)
#[test]
fn dragging_a_slider_of_a_slow_design_asks_for_one_build_at_the_end() {
    let mut rig = rig_of(9.0);
    let finger = Finger::down(&mut rig, 0.3);
    for x in [0.4, 0.5, 0.6, 0.7] {
        finger.to(&mut rig, x);
        rig.must_say("Parameters (1 set)");
    }
    assert!(rig.server.get().pins().is_empty());
    finger.up(&mut rig, 0.7);
    let sent = rig.server.get().pins();
    assert_eq!((sent.len(), rig.server.get().live()), (1, vec![false]));
    let width = width(&sent[0]);
    assert!((155.0..175.0).contains(&width), "{width}");
}

// Value: protects=while dragging the next values go out exactly when the picture of the last ones
// is there, one build at a time, and what the finger holds never jumps to an older answer or with
// new ends of the slider; fails_when=values are sent at every step, on a timer, or before the
// scene has arrived, or the rows of the server count over an unsent edit; why_new=new behaviour;
// seam=FakeServer; no_claim=the camera of the real viewport
#[test]
fn a_quick_design_follows_the_finger_one_build_after_the_other() {
    let mut rig = rig_of(0.4);
    let finger = Finger::down(&mut rig, 0.3);
    assert_eq!(rig.server.get().live(), [true]);
    for x in [0.4, 0.5, 0.6] {
        finger.to(&mut rig, x);
    }
    assert_eq!(rig.server.get().pins().len(), 1, "one build at a time");
    started(&mut rig);
    finger.to(&mut rig, 0.65);
    frames(&mut rig, 1);
    let shown = field(&rig, "width");

    // The build has ended, and the picture is still on its way.
    let build = fakes::done(13);
    rig.server.get().status(build);
    frames(&mut rig, 2);
    assert_eq!(rig.server.get().pins().len(), 1);
    // The rows are those of the first step, and the slider would have other ends now.
    let mut old = rig.server.get().params.clone().unwrap();
    old.rows[0].range = Some([0.0, 400.0]);
    old.rows[0].value = Some(130.0);
    rig.server.get().set_params(old);
    rig.server.get().tuned();
    frames(&mut rig, 2);
    assert_eq!(field(&rig, "width"), shown);
    let sent = rig.server.get().pins();
    assert_eq!((sent.len(), rig.server.get().live()), (2, vec![true, true]));
    assert_eq!(sent[1]["width"].replace("mm", ".0 mm"), shown);

    // They let go while that one is built: what they let go at is wanted now.
    started(&mut rig);
    finger.to(&mut rig, 0.7);
    finger.up(&mut rig, 0.7);
    let sent = rig.server.get().pins();
    assert_eq!(rig.server.get().live(), [true, true, false]);
    assert!((163.0..168.0).contains(&width(&sent[2])), "{sent:?}");
    started(&mut rig);
    rig.server.get().tuned();
    rig.settle();
    assert_eq!(rig.server.get().pins().len(), 3);
    assert_eq!(rig.view.get().fits, Vec::<Vec<u32>>::new());
    assert!(!rig.says("is here"), "no note for every build");
}

// Value: protects=the values under the finger win over a build of older ones that runs when the
// user lets go, also when they were sent already; fails_when=letting go sends nothing because
// nothing changed since; why_new=new behaviour; seam=FakeServer; no_claim=that the server keeps a
// build of the same values (serve/tests/params.rs)
#[test]
fn letting_go_says_that_the_last_values_are_wanted_now() {
    let mut rig = rig_of(0.4);
    let finger = Finger::down(&mut rig, 0.4);
    // The agent's build runs, and these values wait behind it.
    finger.up(&mut rig, 0.4);
    let sent = rig.server.get().pins();
    assert_eq!(rig.server.get().live(), [true, false]);
    assert_eq!(sent[0], sent[1]);
    // Said once.
    rig.settle();
    assert_eq!(rig.server.get().pins().len(), 2);
}

// Value: protects=one slow build does not end the live mode, two in a row do, and a quick one
// brings it back; fails_when=only the last build is looked at, or an average; why_new=the rule is
// new; seam=FakeServer; no_claim=the wall time of real builds
#[test]
fn a_build_that_is_slow_for_once_does_not_end_the_live_mode() {
    let mut rig = rig_of(0.4);
    let finger = Finger::down(&mut rig, 0.1);
    let mut x = 0.1;
    let mut step = |rig: &mut Rig| {
        x += 0.05;
        finger.to(rig, x);
    };
    // A frame is a quarter of a second.
    let build = |rig: &mut Rig, frames_long: usize| {
        started(rig);
        frames(rig, frames_long);
        rig.server.get().tuned();
        frames(rig, 1);
    };
    build(&mut rig, 20);
    step(&mut rig);
    assert_eq!(rig.server.get().live(), [true, true], "slow for once");
    build(&mut rig, 20);
    step(&mut rig);
    assert_eq!(rig.server.get().pins().len(), 2, "slow by now");
    // Holding still asks for a build all the same, and this time it is quick.
    frames(&mut rig, 3);
    assert_eq!(rig.server.get().live(), [true; 3]);
    build(&mut rig, 0);
    step(&mut rig);
    assert_eq!(rig.server.get().live(), [true; 4]);
}

// Value: protects=on a design whose first build was slow (nothing in the cache) the drag still
// becomes live: a build asked for by holding still runs to its picture, however the finger moves
// on; fails_when=every pause ends the build of the one before, so that no picture ever comes and
// no quick build is ever noticed; why_new=seen in a real browser; seam=FakeServer; no_claim=time
#[test]
fn moving_on_after_a_pause_leaves_the_build_alone() {
    let mut rig = rig_of(40.0);
    let finger = Finger::down(&mut rig, 0.1);
    frames(&mut rig, 3);
    assert_eq!(rig.server.get().live(), [true]);
    for x in [0.2, 0.3] {
        finger.to(&mut rig, x);
        frames(&mut rig, 3);
    }
    assert_eq!(rig.server.get().pins().len(), 1);
    rig.server.get().tuning();
    let mut p = rig.server.get().params.clone().unwrap();
    p.rows[0].pin = Some("92mm".into());
    rig.server.get().set_params(p);
    rig.server.get().tuned();
    frames(&mut rig, 2);
    assert_eq!(rig.server.get().live(), [true, true]);
}

// Value: protects=a value that does not build is passed over while dragging: the next one is
// tried, nothing opens over the model, and what is wrong is listed when they let go there;
// fails_when=a failed build is waited for, counts as quick, or opens the list under the finger;
// why_new=new behaviour; seam=FakeServer; no_claim=the words of the errors
#[test]
fn a_value_that_fails_on_the_way_does_not_stop_the_drag() {
    let mut rig = rig_of(0.4);
    let listed = "With the values you try the source has";
    let view = rig.app().view_rect;
    let finger = Finger::down(&mut rig, 0.3);
    finger.to(&mut rig, 0.4);
    started(&mut rig);
    rig.server.get().failed();
    finger.to(&mut rig, 0.5);
    rig.must_say("These values do not build");
    assert!(!rig.says(listed));
    assert_eq!(rig.app().view_rect, view, "the model stays where it is");
    assert_eq!(rig.server.get().live(), [true, true]);
    rig.server.get().tuning();
    frames(&mut rig, 1);
    rig.must_say("These values do not build");
    confirm(&mut rig);
    rig.server.get().tuned();
    finger.to(&mut rig, 0.6);
    assert!(!rig.says("These values do not build"));
    assert_eq!(rig.server.get().live(), [true, true, true]);
    started(&mut rig);
    rig.server.get().failed();
    frames(&mut rig, 2);
    assert!(!rig.says(listed));
    finger.up(&mut rig, 0.6);
    rig.must_say(listed);
}

// Value: protects=the camera stays under a drag, and a part that has grown out of the picture is
// fitted once, when they let go; fails_when=every live build may fit, or none after the drag;
// why_new=fitting was per build; seam=FakeView; no_claim=how the viewport fits
#[test]
fn a_part_dragged_out_of_the_picture_is_fitted_when_they_let_go() {
    let mut rig = rig_of(0.4);
    rig.view.get().outgrown = Some(13);
    let finger = Finger::down(&mut rig, 0.3);
    for x in [0.4, 0.5] {
        finger.to(&mut rig, x);
        started(&mut rig);
        rig.server.get().tuned();
        frames(&mut rig, 1);
    }
    assert!(rig.view.get().fits.is_empty());
    finger.up(&mut rig, 0.5);
    assert_eq!(rig.view.get().fits.len(), 1);
}

// Value: protects=the bar and the panel do not blink at every live build, and a slow one is said
// to be running, with a picture of earlier values; fails_when=the spinner comes at once or never;
// why_new=new behaviour; seam=FakeServer; no_claim=pixels
#[test]
fn only_a_build_that_takes_long_is_worth_a_word() {
    let mut rig = rig_of(0.4);
    let _finger = Finger::down(&mut rig, 0.3);
    rig.server.get().tuning();
    frames(&mut rig, 1);
    assert!(!rig.says("Building…") && !rig.says("earlier values"));
    rig.must_say("Build 12");
    confirm(&mut rig);
    rig.must_say("Building…");
    rig.must_say("Still showing the earlier values");
    let row = rig.h.get_by_label("width slider").rect();
    rig.server.get().tuned();
    frames(&mut rig, 2);
    assert!(!rig.says("earlier values"));
    // Nothing moved under the finger.
    assert_eq!(rig.h.get_by_label("width slider").rect(), row);
}

// Value: protects=after a lost connection the values the server has count, and a finger that is
// still on the slider goes on from where it is; fails_when=an edit or a build awaited on the old
// connection survives it; why_new=numbers of changes are per connection; seam=FakeServer;
// no_claim=messages in the outbox
#[test]
fn a_connection_lost_while_dragging_leaves_the_values_of_the_server() {
    let mut rig = rig_of(0.4);
    let finger = Finger::down(&mut rig, 0.3);
    finger.to(&mut rig, 0.6);
    assert_eq!(rig.server.get().pins().len(), 1);
    rig.server.get().hang_up();
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(rig.server.get().dials, 2);
    let sent = rig.server.get().pins();
    assert_eq!(sent.len(), 2);
    assert!((150.0..155.0).contains(&width(&sent[1])), "{sent:?}");

    // Let go while nobody listens.
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    finger.up(&mut rig, 0.7);
    rig.server.get().down = false;
    for _ in 0..12 {
        rig.settle();
    }
    assert_eq!(rig.server.get().pins().len(), 2);
    assert_eq!(field(&rig, "width"), "120.0 mm");
    let _finger = Finger::down(&mut rig, 0.3);
    assert_eq!(rig.server.get().live().last(), Some(&true));
    assert_eq!(rig.server.get().pins().len(), 3);
}

// Value: protects=an edit of the source under a drag: the value stays under the finger, what it
// is compared with is new, and a row that is gone ends the drag; fails_when=the rows of the new
// source reset the edit, or the drag waits for a row nobody draws; why_new=new behaviour;
// seam=FakeServer; no_claim=what the server does with the pin (serve/tests/params.rs)
#[test]
fn the_agent_edits_the_source_while_the_user_drags() {
    let mut rig = rig_of(0.4);
    let finger = Finger::down(&mut rig, 0.3);
    finger.to(&mut rig, 0.4);
    started(&mut rig);
    finger.to(&mut rig, 0.6);
    frames(&mut rig, 1);
    let held = field(&rig, "width");
    // A new row above it, and another value in the source.
    let mut p = rig.server.get().params.clone().unwrap();
    p.rows[0].own = Some(150.0);
    p.rows[0].range = Some([0.0, 300.0]);
    p.rows.insert(
        0,
        ParamRow {
            name: "wall".into(),
            ..params().rows[1].clone()
        },
    );
    rig.server.get().set_params(p);
    rig.server.get().tuned();
    frames(&mut rig, 1);
    assert_eq!(field(&rig, "width"), held);
    rig.must_say("150 mm in the source");
    assert_eq!(rig.server.get().pins().len(), 2);

    let mut p = rig.server.get().params.clone().unwrap();
    p.rows.retain(|r| r.name != "width");
    rig.server.get().set_params(p);
    rig.server.get().tuned();
    rig.settle();
    assert!(!rig.app().params_panel.dragging());
    finger.up(&mut rig, 0.6);
    let last = rig.server.get().pins().last().cloned().unwrap();
    set(&mut rig, "wall", 5.0);
    let now = rig.server.get().pins().last().cloned().unwrap();
    assert!(last.contains_key("width") && !now.contains_key("width"));
}

// Value: protects=a change of another tab is not undone by the next one of this tab, and shows
// here; fails_when=a tab sends the pins it once had; why_new=edits were a whole set of pins;
// seam=FakeServer; no_claim=two changes of one value at the same moment
#[test]
fn what_another_tab_changes_stays() {
    let mut rig = rig_of(0.4);
    let finger = Finger::down(&mut rig, 0.3);
    finger.to(&mut rig, 0.4);
    let mut p = rig.server.get().params.clone().unwrap();
    p.rows[1].pin = Some("7mm".into());
    // It says how many changes of THIS tab it has, and that is none.
    rig.server.get().set_params_after(p, 0);
    finger.up(&mut rig, 0.5);
    let last = rig.server.get().pins().last().cloned().unwrap();
    assert_eq!(last["bore_d"], "7mm");
    assert!((139.0..141.0).contains(&width(&last)), "{last:?}");
}

// Value: protects=what the page only repeats from its rows is told apart from what the user has
// done since the last change, so that a value which has ended on the server does not come back with
// it; fails_when=all pins count as set, an edit is told twice, or taking one back is not told;
// why_new=seen in a review; seam=FakeServer; no_claim=what the server does with it
// (serve/tests/params.rs)
#[test]
fn a_change_says_which_of_the_values_are_new() {
    let mut rig = rig();
    let last = |rig: &Rig| {
        let server = rig.server.get();
        let Some(ClientMsg::SetParams { pins, edited, .. }) = server.heard.last().cloned() else {
            panic!("{:?}", server.heard.last())
        };
        (pins.len(), edited.unwrap().into_iter().collect::<Vec<_>>())
    };
    let new = |name: &str| vec![(name.to_string(), 1)];
    set(&mut rig, "bore_d", 6.4);
    assert_eq!(last(&rig), (2, new("bore_d")));
    // The server has not said yet that it has it. It was told all the same.
    set(&mut rig, "bores", 5.0);
    assert_eq!(last(&rig), (3, new("bores")));
    confirm(&mut rig);
    rig.click("Reset bore_d");
    assert_eq!(last(&rig), (2, new("bore_d")));
}

// Value: protects=another number that has got the name of the one under the finger, or of one that
// was just set: neither goes to it; fails_when=rows are told apart by their names alone;
// why_new=seen in a review; seam=FakeServer; no_claim=when a name means another number
// (datum-core tune)
#[test]
fn what_was_set_before_a_name_changed_hands_is_not_for_the_new_one() {
    let mut rig = rig_of(0.4);
    let finger = Finger::down(&mut rig, 0.3);
    finger.to(&mut rig, 0.6);
    assert_eq!(rig.server.get().pins().len(), 1);
    // The source has another call now. The page had not sent its last step.
    let mut p = params();
    p.rows[0].since = 14;
    p.rows[0].pin = None;
    p.rows[0].value = Some(100.0);
    rig.server.get().set_params_after(p, 0);
    rig.server.get().tuned();
    frames(&mut rig, 2);
    assert_eq!(field(&rig, "width"), "100.0 mm");
    assert!(!rig.app().params_panel.dragging());
    finger.to(&mut rig, 0.7);
    finger.up(&mut rig, 0.7);
    assert_eq!(field(&rig, "width"), "100.0 mm");
    let told = rig.server.get().pins().split_off(1);
    assert!(
        told.iter().all(|pins| !pins.contains_key("width")),
        "{told:?}"
    );
    // Taken hold of anew, it is this one that is meant.
    set(&mut rig, "width", 110.0);
    let heard = rig.server.get().heard.last().cloned();
    let Some(ClientMsg::SetParams { edited, .. }) = heard else {
        panic!("{heard:?}")
    };
    assert_eq!(edited, Some([("width".to_string(), 14)].into()));
}

// Value: protects=the bar never says for longer than a moment that a build is on screen whose model
// is still on its way; fails_when=nothing asks for the frame in which that is said; why_new=seen in
// a review; seam=FakeServer; no_claim=that the browser keeps to the time
#[test]
fn a_model_that_is_late_after_a_quick_build_is_said_to_be_missing() {
    let mut rig = rig_of(0.1);
    rig.server.get().tuning();
    rig.server.get().status(fakes::done(13));
    frames(&mut rig, 1);
    rig.must_say("Build 13");
    assert!(!rig.says("receiving the model"));
    let output = &rig.h.output().viewport_output;
    let next = output[&egui::ViewportId::ROOT].repaint_delay.as_secs_f64();
    assert!(next <= crate::app::params::CALM, "in {next} s");
    frames(&mut rig, 3);
    rig.must_say("receiving the model");
    rig.server.get().tuned();
    frames(&mut rig, 1);
    assert!(!rig.says("receiving the model"));
}

// Value: protects=what the server would refuse is not sent; fails_when=the button does not count;
// why_new=new limit; seam=FakeServer; no_claim=the limit on the server (serve/tests/messages.rs)
#[test]
fn more_values_than_a_message_takes_cannot_be_sent() {
    for (rows, can) in [(MAX_PARAMETERS, true), (MAX_PARAMETERS + 1, false)] {
        let mut p = grouped(rows);
        for r in &mut p.rows {
            r.pin = Some("7mm".into());
        }
        let mut server = FakeServer::with(demo::scene(12));
        server.params = Some(p);
        let mut rig = Rig::new(server);
        rig.click(&format!("Parameters ({rows} set)"));
        let send = rig.h.get_by_label("Send to agent");
        assert_eq!(send.accesskit_node().is_disabled(), !can, "{rows}");
    }
}

/// The parameters of a small machine, the way a real one has them. Two are changed.
pub fn machine() -> Params {
    let row = |group: &str, name: &str, value: f64, line, doc: &str| ParamRow {
        name: format!("{}.{name}", group.split(' ').next_back().unwrap()),
        group: Some((group.into(), name.into())),
        doc: (!doc.is_empty()).then(|| doc.into()),
        value: Some(value),
        own: Some(value),
        range: Some([0.0, 2.0 * value]),
        source: Some(SourceRef {
            file: "rahmen.datum".into(),
            line,
            excerpt: format!("{value}mm"),
            ..Default::default()
        }),
        ..params().rows[1].clone()
    };
    let changed = |to: f64, row: ParamRow| ParamRow {
        value: Some(to),
        pin: Some(format!("{to}mm")),
        ..row
    };
    let rahmen = "context c";
    Params {
        of: ParamsOf::Design,
        rows: vec![
            changed(4.0, row(rahmen, "tb", 3.0, 12, "Thickness of the sheet.")),
            row(rahmen, "hub", 40.0, 13, "How far the lid goes up."),
            changed(
                25.0,
                ParamRow {
                    formula: Some("(breite - 2 * rand) / (bores - 1)".into()),
                    ..row(rahmen, "pitch", 30.0, 14, "")
                },
            ),
            ParamRow {
                formula: Some("tb + 0.2mm".into()),
                ..row(rahmen, "slot", 4.2, 15, "")
            },
            row(
                "lib::kopf",
                "width",
                120.0,
                48,
                "How wide the head plate is, outside.",
            ),
            row("lib::kopf", "bore_d", 6.0, 48, "Room for the M6 screws."),
            row("leg@left", "length", 90.0, 52, ""),
        ],
        heard: 0,
    }
}

/// A design with parameters under two headings.
pub fn grouped(rows: usize) -> Params {
    let row = |i: usize| {
        let (group, name) = match i < rows - 2 {
            true => ("Cfg c", format!("p{i}")),
            false => ("plate", format!("q{i}")),
        };
        ParamRow {
            name: format!("{}.{name}", if group == "plate" { "plate" } else { "c" }),
            group: Some((group.into(), name)),
            source: Some(SourceRef {
                file: "cfg.datum".into(),
                line: 10 + i as u32,
                excerpt: "3mm".into(),
                ..Default::default()
            }),
            ..params().rows[1].clone()
        }
    };
    Params {
        of: ParamsOf::Design,
        rows: (0..rows).map(row).collect(),
        heard: 0,
    }
}

fn rig_with_design(rows: usize) -> Rig {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(grouped(rows));
    let mut rig = Rig::new(server);
    rig.click("Parameters");
    rig
}

// Value: protects=the rows of a whole design stand under their headings with the place they are
// set at, can be folded and searched, and a design with many begins folded; fails_when=headings or
// places are not drawn, or a search does not open what it finds; why_new=new kind of panel;
// seam=FakeServer; no_claim=which rows a design has (datum-core tune)
#[test]
fn the_rows_of_a_design_stand_under_headings_and_can_be_searched() {
    let mut rig = rig_with_design(6);
    rig.must_say("The whole design");
    rig.must_say("cfg.datum:10");
    assert!(!rig.says("Find a parameter"), "six can be seen at once");
    assert!(rig.h.query_by_label("Save").is_none());
    rig.click("Cfg c, 4 parameters");
    assert!(!rig.says("cfg.datum:10"));
    rig.must_say("cfg.datum:14");

    let mut rig = rig_with_design(40);
    assert!(!rig.says("cfg.datum:"), "all folded");
    rig.click("plate, 2 parameters");
    rig.must_say("cfg.datum:49");
    for (typed, found, not) in [
        ("p17", "cfg.datum:27", "cfg.datum:49"),
        ("datum:49", "cfg.datum:49", "cfg.datum:27"),
        ("PLATE q38", "cfg.datum:48", "cfg.datum:49"),
    ] {
        rig.h
            .get_by_label("Find a parameter, a file or a line")
            .focus();
        rig.settle();
        rig.type_over(typed);
        rig.must_say(found);
        assert!(!rig.says(not), "{typed}");
    }
    rig.type_over("nonsense");
    rig.must_say("Nothing has that name");
    rig.click("Clear the search");
    // What is changed is in sight, whatever is folded.
    let mut p = grouped(40);
    p.rows[3].pin = Some("7mm".into());
    rig.server.get().set_params(p);
    rig.settle();
    rig.must_say("cfg.datum:13");
    rig.must_say("6 mm in the source");
}

fn sent_values(rig: &Rig) -> Vec<ViewerMessage> {
    let server = rig.server.get();
    let with = server.sent().into_iter();
    with.filter(|m| !m.parameters.is_empty()).cloned().collect()
}

// Value: protects=one click sends the changed values with their place, the old value and the
// formula they replace, without a text, and leaves alone what the user is writing;
// fails_when=unchanged or unconfirmed values go out, or the draft is sent or cleared;
// why_new=new button; seam=FakeServer; no_claim=what the agent reads (cli_mcp.rs)
#[test]
fn the_changed_values_go_to_the_agent_with_one_click() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    rig.server.get().set_params(p);
    rig.hit("bore_hole", 2, "");
    rig.type_message("Move this 2 mm");
    set(&mut rig, "pitch", 25.0);
    // Back at what the source says is no change.
    set(&mut rig, "bore_d", 6.0);
    rig.click("Send to agent");
    assert!(
        sent_values(&rig).is_empty(),
        "the server has not looked at them yet"
    );
    confirm(&mut rig);
    let sent = sent_values(&rig);
    assert_eq!(sent.len(), 1);
    let m = &sent[0];
    assert!(m.text.is_empty() && m.picks.is_empty() && m.measurements.is_empty());
    let said: Vec<_> = (m.parameters.iter())
        .map(|c| (c.name.as_str(), c.from.as_deref(), c.to.as_str()))
        .collect();
    assert_eq!(
        said,
        [
            ("width", Some("100mm"), "120mm"),
            ("pitch", Some("30mm"), "25mm")
        ]
    );
    assert_eq!(m.parameters[0].source.as_ref().unwrap().line, 12);
    let formula = "(width - 2 * margin) / (bores - 1)";
    assert_eq!(m.parameters[1].formula.as_deref(), Some(formula));
    assert_eq!(rig.app().written(), "Move this 2 mm");
    assert_eq!(rig.selected(), ["bore_hole"]);
    // It is in the conversation, with how it stands, and not to be sent twice.
    rig.must_say("100 mm → 120 mm");
    rig.must_say("Sent: on its way");
    let sent = rig.h.get_by_label("Sent to agent");
    assert!(sent.accesskit_node().is_disabled());
    set(&mut rig, "pitch", 26.0);
    let again = rig.h.get_by_label("Send to agent");
    assert!(!again.accesskit_node().is_disabled());
}

/// From the field straight to the button: what was typed is sent, once the server has taken it.
#[test]
fn a_value_that_is_refused_does_not_go_to_the_agent() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    rig.server.get().set_params(p.clone());
    rig.settle();
    let role = egui::accesskit::Role::SpinButton;
    let at = rig.h.get_by_role_and_label(role, "bore_d").rect().center();
    rig.mouse_click(at);
    rig.type_over("7 bananas");
    let button = rig.h.get_by_label("Send to agent").rect().center();
    rig.mouse_click(button);
    assert_eq!(
        rig.server.get().pins().last().unwrap()["bore_d"],
        "7 bananas"
    );
    p.rows[1].pin = Some("7 bananas".into());
    p.rows[1].error = Some("not a length".into());
    rig.server.get().set_params(p);
    rig.settle();
    assert!(sent_values(&rig).is_empty());
    let button = rig.h.get_by_label("Send to agent");
    assert!(button.accesskit_node().is_disabled());
}

/// Nothing is changed, or nobody would read it.
#[test]
fn there_is_nothing_to_send_without_a_change_or_an_agent() {
    let mut rig = rig_with_design(6);
    let off = |rig: &Rig| {
        let button = rig.h.get_by_label("Send to agent");
        button.accesskit_node().is_disabled()
    };
    assert!(off(&rig));
    set(&mut rig, "c.p1", 7.0);
    assert!(!off(&rig));
    rig.server.get().say(ServerMsg::Agent {
        link: AgentLink::Ended,
    });
    rig.settle();
    assert!(off(&rig));
    let rig = alone([1280.0, 800.0]);
    assert!(rig.h.query_by_label("Send to agent").is_none());
}

/// It is not in the panel any more, but the picture is older than that.
#[test]
fn the_bar_names_what_the_picture_has_and_the_source_not() {
    let mut rig = Rig::ready();
    assert!(!rig.says("values not in the source"));
    let change = ParamChange {
        name: "c.tb".into(),
        source: None,
        from: Some("3mm".into()),
        to: "4mm".into(),
        formula: None,
    };
    rig.server.get().status(BuildStatus {
        tried: vec![change],
        ..fakes::done(12)
    });
    rig.settle();
    let at = rig.h.get_by_label("values not in the source").rect();
    rig.point_at(at.center());
    frames(&mut rig, 4);
    rig.must_say("c.tb = 4 mm instead of 3 mm");
}

#[test]
fn holding_the_slider_still_is_enough() {
    let mut rig = rig();
    let rail = rig.h.get_by_label("width slider").rect();
    let at = egui::pos2(rail.center().x, rail.center().y);
    rig.h.hover_at(at);
    rig.h.drag_at(at);
    rig.settle();
    assert_eq!(rig.server.get().pins().len(), 1);
}

#[test]
fn a_typed_value_may_lie_beyond_the_slider() {
    let mut rig = rig();
    set(&mut rig, "width", 500.0);
    assert_eq!(rig.server.get().pins(), [pins(&[("width", "500mm")])]);
    confirm(&mut rig);
    for _ in 0..4 {
        rig.settle();
    }
    // Showing it is not changing it.
    assert_eq!(rig.server.get().pins().len(), 1);
}

/// Click into the field of `name`, type `text` over what is there (or nothing), and leave by `key`.
fn type_into(rig: &mut Rig, name: &str, text: Option<&str>, key: egui::Key) {
    let role = egui::accesskit::Role::SpinButton;
    let at = rig.h.get_by_role_and_label(role, name).rect().center();
    rig.point_at(at);
    rig.mouse_click(at);
    if let Some(text) = text {
        rig.type_over(text);
    }
    rig.key(key);
}

/// The panel with another row in the place of `bore_d`.
fn rig_with(row: ParamRow) -> Rig {
    let mut rig = rig();
    let mut p = params();
    p.rows[1] = row;
    rig.server.get().set_params(p);
    rig.settle();
    rig
}

/// The field shows fewer digits than the value has. That is no edit, and must not take the place
/// of a formula.
#[test]
fn a_field_that_is_only_visited_changes_nothing() {
    for value in [Some(100.0 / 3.0), Some(0.1 + 0.2), Some(12.3456789), None] {
        for key in [egui::Key::Tab, egui::Key::Enter, egui::Key::Escape] {
            let mut rig = rig_with(ParamRow {
                value,
                formula: value.map(|_| "width / 3".into()),
                ..params().rows[1].clone()
            });
            // Nor does what was typed and taken back, for this visit and the next.
            type_into(&mut rig, "bore_d", Some("7"), egui::Key::Escape);
            type_into(&mut rig, "bore_d", None, key);
            let sent = rig.server.get().pins();
            assert!(sent.is_empty(), "{value:?} {key:?}: {sent:?}");
            rig.must_say("Parameters (1 set)");
        }
    }
}

#[test]
fn a_typed_number_is_sent_as_it_was_typed() {
    for (dimension, unit, value, text, pin) in [
        ("Length", "mm", Some(6.0), "1.5875", "1.5875mm"),
        ("Length", "mm", Some(6.0), "0,0004 mm", "0.0004mm"),
        ("Angle", "deg", Some(2.0), "7.125°", "7.125deg"),
        ("Force", "N", Some(2.0), "1234.5678", "1234.5678N"),
        // What is wrong with these the server says.
        ("Count", "", Some(4.0), "2.5", "2.5"),
        ("Length", "mm", Some(6.0), "nan", "nan"),
        // The number the field shows, but from now on held, and only with the digits one sees.
        ("Length", "mm", Some(6.0), "6", "6mm"),
        ("Length", "mm", Some(6.0), "6.0", "6mm"),
        ("Length", "mm", Some(33.4), "33.4", "33.4mm"),
        ("Length", "mm", Some(33333.3333), "33333.3", "33333.3mm"),
        ("Count", "", Some(4.0), "4", "4"),
        // Needed and without a value, so there is nothing to see in the field.
        ("Length", "mm", None, "0", "0mm"),
        ("Count", "", None, "0", "0"),
    ] {
        let mut rig = rig_with(ParamRow {
            dimension: dimension.into(),
            unit: unit.into(),
            value,
            formula: value.map(|_| "width / 3".into()),
            ..params().rows[1].clone()
        });
        let before = rig
            .h
            .get_by_role_and_label(egui::accesskit::Role::SpinButton, "bore_d");
        eprintln!("{:?}", before.value());
        type_into(&mut rig, "bore_d", Some(text), egui::Key::Enter);
        let sent = rig.server.get().pins();
        let wanted = pins(&[("bore_d", pin), ("width", "120mm")]);
        assert_eq!(sent, [wanted], "{text}");
        assert!(!rig.says("needs a value"), "{text}");
    }
}

/// What is no number goes to the server, which says in the row what is wrong with it.
#[test]
fn a_typed_text_that_is_no_number_is_not_dropped_silently() {
    let mut rig = rig();
    type_into(&mut rig, "width", Some("12 bananas"), egui::Key::Enter);
    assert_eq!(rig.server.get().pins(), [pins(&[("width", "12 bananas")])]);
}

/// Only for parameters: after an edit of the agent the camera stays where the user put it.
#[test]
fn a_part_tuned_out_of_the_picture_is_fitted_again() {
    for (trigger, fits) in [(Trigger::Params, 1), (Trigger::Agent, 0)] {
        let mut rig = rig();
        rig.view.get().outgrown = Some(13);
        rig.server.get().status(BuildStatus {
            generation: 13,
            state: BuildState::Running { trigger },
            shown: Some(12),
            finished: Some(12),
            tried: vec![],
        });
        rig.server.get().rebuilt(demo::scene(13));
        rig.settle();
        assert_eq!(rig.view.get().fits.len(), fits, "{trigger:?}");
    }
}

/// `datum configure`: a session without an agent.
fn alone(size: [f32; 2]) -> Rig {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(params());
    server.agent = AgentLink::Absent;
    Rig::sized(server, size, egui::Theme::Dark)
}

#[test]
fn without_an_agent_the_parameters_are_open_and_nothing_speaks_of_one() {
    for size in [[1280.0, 800.0], [760.0, 600.0]] {
        let mut rig = alone(size);
        rig.must_say("How wide the head plate is, outside.");
        assert!(rig.h.query_by_label("Message to the agent").is_none());
        assert!(rig.h.query_by_label("Send").is_none());
        assert!(!rig.says("Agent") && !rig.says("agent"), "{size:?}");
        // There is no box to write into, so the key must not swallow the next ones.
        rig.h.event(egui::Event::Text("/".into()));
        rig.settle();
        rig.key(egui::Key::M);
        assert!(rig.app().measure.on);
    }
}

#[test]
fn without_an_agent_the_tools_work_and_the_tab_stays_where_it_was_put() {
    let mut rig = alone([1280.0, 800.0]);
    set(&mut rig, "bore_d", 6.4);
    assert_eq!(rig.server.get().pins().len(), 1);
    rig.hit("bore_hole", 2, "");
    assert_eq!(rig.selected(), ["bore_hole"]);
    rig.key(egui::Key::S);
    assert!(rig.view.get().look.section.is_some());

    rig.click("Parts");
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    rig.server.get().hang_up();
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(rig.server.get().dials, 2);
    rig.must_say("2101_kopf");
    assert!(!rig.says("How wide the head plate is"));
}

#[test]
fn the_end_of_datum_configure_is_not_the_end_of_an_agent() {
    let mut rig = alone([1280.0, 800.0]);
    rig.server.get().say(ServerMsg::Agent {
        link: AgentLink::Ended,
    });
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    rig.must_say("datum configure has ended.");
    assert!(!rig.says("agent"));
    assert!(rig.h.query_by_label("Message to the agent").is_none());
}
