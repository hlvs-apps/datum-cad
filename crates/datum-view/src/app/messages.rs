//! The message bar: what is said to the agent and what comes back.

use datum_view_proto::{
    AgentLink, MeasureContext, MessageRecord, MessageState, ParamChange, PickContext, PickScope,
    PickedNode, ViewerMessage, MAX_MEASUREMENTS, MAX_MESSAGE_TEXT, MAX_PICKS,
};
use egui::{Key, RichText, Ui};

use super::icons::{self, Icon};
use super::selection::Selection;
use super::theme::{self, tokens};
use super::{overlay, words, Action};

/// The height of a pick's chip.
const CHIP: f32 = 28.0;

/// The button, with the gap before it.
const SEND: f32 = 80.0;
/// So much of the line is for the words, or the chips get a line of their own.
const WORDS: f32 = 320.0;

/// A measurement in the message.
pub struct Attached {
    pub context: MeasureContext,
    /// The result it is, while that is there: its exact number may still be on the way.
    pub entry: Option<u64>,
}

impl Attached {
    /// One whose result is not on this page.
    pub fn alone(context: MeasureContext) -> Self {
        Attached {
            context,
            entry: None,
        }
    }
}

/// What the user is writing.
#[derive(Default)]
pub struct Draft {
    pub text: String,
    /// Picks from earlier builds that were attached while this was being written.
    pub kept: Vec<PickContext>,
    /// Measurements the user attached.
    pub measured: Vec<Attached>,
    /// Room for more of the conversation.
    tall: bool,
    /// Put the cursor into the box.
    pub focus: bool,
    /// So many chips did not fit beside the words, in a line as long as this.
    crowded: Option<(usize, f32)>,
    /// How high the box was in which a long text was scrolled in the last frame.
    boxed: Option<f32>,
    /// For so many frames more its cursor is followed, until the window has its new shape.
    follow: u8,
}

impl Draft {
    /// The scene is about to change: what the text refers to stays with it.
    pub fn keep(&mut self, selection: &Selection) {
        if self.text.trim().is_empty() {
            self.kept.clear();
        } else {
            self.kept
                .extend(selection.picks.iter().map(|p| p.context.clone()));
        }
    }

    /// There is nothing in it that another message would push out.
    pub fn is_free(&self) -> bool {
        self.text.trim().is_empty() && self.measured.is_empty()
    }

    pub fn picks(&self, selection: &Selection) -> Vec<PickContext> {
        let live = selection.picks.iter().map(|p| p.context.clone());
        self.kept.iter().cloned().chain(live).collect()
    }
}

/// A message the server did not take.
pub struct Refused {
    pub message: ViewerMessage,
    pub why: String,
}

pub struct Around<'a> {
    pub messages: &'a [MessageRecord],
    /// Sent, but not yet confirmed by the server.
    pub outbox: &'a [ViewerMessage],
    pub refused: &'a [Refused],
    pub selection: &'a Selection,
    pub link: Option<AgentLink>,
    pub online: bool,
    pub generation: Option<u64>,
}

impl Around<'_> {
    /// Nothing was said yet.
    fn silent(&self) -> bool {
        self.messages.is_empty() && self.outbox.is_empty() && self.refused.is_empty()
    }
}

pub fn box_id() -> egui::Id {
    egui::Id::unique("message to the agent")
}

/// Why Send is off, in words for the tooltip; `None`: it is on.
fn blocked(draft: &Draft, around: &Around) -> Option<String> {
    let over = draft.text.len().saturating_sub(MAX_MESSAGE_TEXT);
    if around.link == Some(AgentLink::Ended) {
        Some("The agent session has ended, nobody would read it".into())
    } else if !around.online {
        Some("Not connected. Your text stays here until the connection is back".into())
    } else if draft.text.trim().is_empty() {
        Some("Write something first".into())
    } else if over > 0 {
        Some(format!("{over} characters too long"))
    } else if draft.kept.len() + around.selection.picks.len() > MAX_PICKS {
        Some(format!("At most {MAX_PICKS} things can be selected"))
    } else if draft.measured.len() > MAX_MEASUREMENTS {
        Some(format!(
            "At most {MAX_MEASUREMENTS} measurements can be attached"
        ))
    } else {
        None
    }
}

pub fn show(ui: &mut Ui, draft: &mut Draft, around: &Around, out: &mut Vec<Action>) {
    conversation(ui, draft, around, out);
    write(ui, draft, around, Beside::Nothing, out);
}

/// What stands before the line to write in.
enum Beside<'a> {
    Nothing,
    /// A button that shows the conversation, or not; and `close` one that takes the line away.
    Talk {
        talk: &'a mut bool,
        unread: usize,
        close: bool,
    },
}

/// For over the model and for a low window: the line to write in, and the conversation only when
/// it is asked for. `close`: the line can be taken away.
pub fn line(
    ui: &mut Ui,
    draft: &mut Draft,
    around: &Around,
    (talk, unread): (&mut bool, usize),
    close: bool,
    out: &mut Vec<Action>,
) {
    if *talk && !around.silent() {
        let most = ui.ctx().content_rect().height() * 0.4;
        list(ui, draft, around, most, out);
        ui.separator();
    }
    let beside = Beside::Talk {
        talk,
        unread,
        close,
    };
    write(ui, draft, around, beside, out);
}

fn conversation(ui: &mut Ui, draft: &mut Draft, around: &Around, out: &mut Vec<Action>) {
    if around.silent() {
        return;
    }
    let share = if draft.tall { 0.5 } else { 0.14 };
    let most = (ui.ctx().content_rect().height() * share).max(72.0);
    ui.horizontal_top(|ui| {
        let button = ui.spacing().interact_size.y + ui.spacing().item_spacing.x + 2.0;
        let size = egui::vec2(ui.available_width() - button, 0.0);
        let down = egui::Layout::top_down(egui::Align::Min);
        ui.allocate_ui_with_layout(size, down, |ui| {
            list(ui, draft, around, most, out);
        });
        let (icon, label) = if draft.tall {
            (Icon::Down, "Show less of the conversation")
        } else {
            (Icon::Up, "Show more of the conversation")
        };
        if icons::button(ui, icon, label, "", false).clicked() {
            draft.tall = !draft.tall;
        }
    });
    ui.separator();
}

/// How a message stands that the server has not confirmed.
pub fn outbox_state(online: bool) -> &'static str {
    if online {
        "sending"
    } else {
        "waiting for the connection"
    }
}

/// What was said, not higher than `most`, with the end of it in sight.
fn list(ui: &mut Ui, draft: &Draft, around: &Around, most: f32, out: &mut Vec<Action>) {
    egui::ScrollArea::vertical()
        .id_salt("conversation")
        .max_height(most)
        // The panel around this is as high as its content was. Left to itself the list
        // takes what it finds, and so never grows.
        .min_scrolled_height(most)
        .auto_shrink([false, true])
        .stick_to_bottom(true)
        .show(ui, |ui| {
            for m in around.messages {
                record(ui, m, around.link);
            }
            for m in around.outbox {
                message(ui, m, outbox_state(around.online), false);
            }
            for (i, r) in around.refused.iter().enumerate() {
                message(ui, &r.message, &format!("not taken: {}", r.why), false);
                let button = egui::Button::new("Write it again").small();
                let back = ui
                    .add_enabled(draft.is_free(), button)
                    .on_disabled_hover_text("First send or clear what you are writing now");
                if back.clicked() {
                    out.push(Action::Correct(i));
                }
            }
        });
}

fn record(ui: &mut Ui, m: &MessageRecord, link: Option<AgentLink>) {
    let t = tokens(ui);
    let state = words::message_state(m.state, link);
    message(ui, &m.message, state, m.state == MessageState::Answered);
    if let (Some(now), Some(then)) = (
        m.sent_at_generation,
        m.message.picks.iter().map(|p| p.generation).min(),
    ) {
        ui.label(
            RichText::new(format!(
                "Picked in {}; the model was already at build {now} when this was sent.",
                words::build(then)
            ))
            .small()
            .color(t.warn),
        );
    }
    for reply in &m.replies {
        ui.horizontal_top(|ui| {
            ui.add_space(22.0);
            ui.label(RichText::new("Agent").small().color(t.accent));
            ui.add(egui::Label::new(RichText::new(reply).color(t.strong)).wrap());
        });
    }
}

fn message(ui: &mut Ui, m: &ViewerMessage, state: &str, answered: bool) {
    let t = tokens(ui);
    // As high as a chip, so that text and chips stand level.
    let chips = m.picks.len() + m.measurements.len() + m.parameters.len();
    let high = theme::in_line(ui, if chips == 0 { 20.0 } else { CHIP });
    let normal = std::mem::replace(&mut ui.spacing_mut().interact_size.y, high);
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("You").small().color(t.weak));
        for p in &m.picks {
            chip(ui, p, None, false);
        }
        for d in &m.measurements {
            measured(ui, d, false, false);
        }
        values(ui, &m.parameters);
        if !m.text.is_empty() {
            ui.label(&m.text);
        }
        let color = if answered { t.ok } else { t.weak };
        ui.label(RichText::new(format!("· {state}")).small().color(color));
    });
    ui.spacing_mut().interact_size.y = normal;
}

/// The values from the parameter panel, a small label for each.
fn values(ui: &mut Ui, all: &[ParamChange]) {
    const SHOWN: usize = 6;
    let t = tokens(ui);
    let line = |c: &ParamChange| {
        let from = c.from.as_deref().map(words::value);
        let from = from.map_or(String::new(), |from| format!("{from} → "));
        format!("{from}{}", words::value(&c.to))
    };
    for c in all.iter().take(SHOWN) {
        chip_frame(t, false).show(ui, |ui| {
            ui.spacing_mut().item_spacing.x = 5.0;
            ui.spacing_mut().interact_size.y = theme::in_line(ui, 20.0);
            ui.horizontal(|ui| {
                ui.label(&c.name);
                let r = ui.label(RichText::new(line(c)).color(t.strong));
                if let Some(at) = &c.source {
                    r.on_hover_text(words::place(at));
                }
            });
        });
    }
    if let Some(rest) = all.get(SHOWN..).filter(|rest| !rest.is_empty()) {
        let list: Vec<String> = (rest.iter().map(|c| format!("{}  {}", c.name, line(c)))).collect();
        ui.weak(format!("and {} more", rest.len()))
            .on_hover_text(list.join("\n"));
    }
}

fn chip_frame(t: &theme::Tokens, stale: bool) -> egui::Frame {
    egui::Frame::new()
        .fill(t.card)
        .stroke(egui::Stroke::new(1.0, if stale { t.warn } else { t.line }))
        .corner_radius(6)
        .inner_margin(egui::Margin::symmetric(6, 1))
}

/// What a pick is called on its chip.
pub fn pick_name(p: &PickContext) -> String {
    let name = p.path.last().map_or("?", |n| n.name.as_str());
    match (p.scope, &p.face) {
        (PickScope::Face, Some(f)) => {
            format!(
                "{} of {name}",
                words::surface_name(&f.surface).to_lowercase()
            )
        }
        _ => name.to_owned(),
    }
}

/// A pick as a small label; whether its cross was clicked.
fn chip(ui: &mut Ui, p: &PickContext, number: Option<usize>, stale: bool) -> bool {
    let t = tokens(ui);
    let name = pick_name(p);
    let mut gone = false;
    chip_frame(t, stale).show(ui, |ui| {
        ui.spacing_mut().item_spacing.x = 5.0;
        ui.spacing_mut().interact_size.y = theme::in_line(ui, 20.0);
        ui.horizontal(|ui| {
            if let Some(n) = number {
                ui.label(RichText::new(n.to_string()).small().color(t.accent));
            }
            // In a slim window it says only what it is.
            let slim = overlay::slim(ui);
            let few = match slim {
                true => shortened(&name),
                false => name.clone(),
            };
            ui.label(RichText::new(few).color(t.strong))
                .on_hover_text(path_words(p));
            // Six pegs of a pattern and four bores of a loop have one name and one line.
            if let Some(which) = p.path.last().and_then(which) {
                ui.label(RichText::new(which).small().color(t.accent));
            }
            let source = p.path.last().and_then(|n| n.source.as_ref());
            if let Some(at) = source.filter(|_| !slim) {
                ui.label(RichText::new(words::place(at)).monospace().color(t.weak));
            }
            if stale {
                ui.label(
                    RichText::new(words::build(p.generation))
                        .small()
                        .color(t.warn),
                )
                .on_hover_text(
                    "The model was rebuilt since you picked this. The agent is told exactly \
                     what you picked and in which build.",
                );
            }
            if number.is_some() {
                let label = format!("Remove {name} from the message");
                gone = icons::button(ui, Icon::Close, &label, "", false).clicked();
            }
        });
    });
    gone
}

/// The beginning of a long name.
fn shortened(name: &str) -> String {
    const MOST: usize = 24;
    if name.chars().count() <= MOST {
        return name.to_owned();
    }
    let start: String = name.chars().take(MOST - 1).collect();
    format!("{}…", start.trim_end())
}

/// Which of the things with this name: `#6` of a pattern, `i = 2` of a loop.
fn which(n: &PickedNode) -> Option<String> {
    match n.copy {
        Some(copy) => Some(format!("#{}", copy + 1)),
        None => words::pass(&n.chain),
    }
}

fn path_words(p: &PickContext) -> String {
    let names: Vec<&str> = p.path.iter().map(|n| n.name.as_str()).collect();
    names.join(" › ")
}

fn attached(ui: &mut Ui, draft: &mut Draft, around: &Around, out: &mut Vec<Action>) {
    ui.weak("About");
    let mut gone = None;
    for (i, p) in draft.kept.iter().enumerate() {
        let stale = Some(p.generation) != around.generation;
        if chip(ui, p, Some(i + 1), stale) {
            gone = Some(i);
        }
    }
    for (i, p) in around.selection.picks.iter().enumerate() {
        if chip(ui, &p.context, Some(draft.kept.len() + i + 1), false) {
            out.push(Action::Unpick(i));
        }
    }
    if let Some(i) = gone {
        draft.kept.remove(i);
    }
    let stale = |m: &MeasureContext| Some(m.generation) != around.generation;
    let mut gone = None;
    for (i, m) in draft.measured.iter().map(|a| &a.context).enumerate() {
        if measured(ui, m, true, stale(m)) {
            gone = Some(i);
        }
    }
    if let Some(i) = gone {
        draft.measured.remove(i);
    }
}

/// A measurement as a small label; whether its cross was clicked.
fn measured(ui: &mut Ui, m: &MeasureContext, removable: bool, stale: bool) -> bool {
    let t = tokens(ui);
    let mut gone = false;
    chip_frame(t, stale).show(ui, |ui| {
        ui.spacing_mut().item_spacing.x = 5.0;
        ui.spacing_mut().interact_size.y = theme::in_line(ui, 20.0);
        ui.horizontal(|ui| {
            let (rect, _) = ui.allocate_exact_size(egui::vec2(14.0, 14.0), egui::Sense::hover());
            icons::paint(ui.painter(), rect, Icon::Ruler, t.accent);
            let ends: Vec<&str> = m.ends.iter().map(|e| e.name.as_str()).collect();
            ui.label(RichText::new(&m.shown).color(t.strong))
                .on_hover_text(ends.join(" to "));
            if stale {
                let build = words::build(m.generation);
                ui.label(RichText::new(build).small().color(t.warn))
                    .on_hover_text("The model was rebuilt since you measured this.");
            }
            if removable {
                let label = format!("Remove {} from the message", m.shown);
                gone = icons::button(ui, Icon::Close, &label, "", false).clicked();
            }
        });
    });
    gone
}

/// The line itself.
fn write(ui: &mut Ui, draft: &mut Draft, around: &Around, beside: Beside, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let id = box_id();
    let ended = around.link == Some(AgentLink::Ended);
    let has_focus = ui.memory(|m| m.has_focus(id));
    // Before the text field takes it for a new line; that is Shift+Enter.
    let enter = has_focus
        && ui.input_mut(|i| {
            !i.modifiers.shift
                && (i.consume_key(egui::Modifiers::NONE, Key::Enter)
                    || i.consume_key(egui::Modifiers::COMMAND, Key::Enter))
        });
    let stop = blocked(draft, around);
    // What the message is about stands beside its words while there is room: then the 3D view
    // keeps its size at a click, and the model its place under the pointer.
    let chips = draft.kept.len() + around.selection.picks.len() + draft.measured.len();
    let line = ui.available_width();
    let crowded = |(n, w): (usize, f32)| chips >= n && line <= w;
    let chips_beside = !draft.crowded.is_some_and(crowded);
    if chips > 0 && !chips_beside {
        let high = theme::in_line(ui, CHIP);
        let normal = std::mem::replace(&mut ui.spacing_mut().interact_size.y, high);
        if overlay::slim(ui) {
            // Always one line, which can be pushed to the side: several would take the model
            // the little room it has. The latest is in sight.
            egui::ScrollArea::horizontal()
                .id_salt("about")
                .stick_to_right(true)
                // It would take room of its own as soon as there is something to push.
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                .show(ui, |ui| {
                    ui.horizontal(|ui| attached(ui, draft, around, out));
                });
        } else {
            ui.horizontal_wrapped(|ui| attached(ui, draft, around, out));
        }
        ui.spacing_mut().interact_size.y = normal;
    }
    // All in this line are as high as the button, so that they stand level.
    let high = ui.spacing().interact_size.y.max(30.0);
    ui.spacing_mut().interact_size.y = high;
    ui.horizontal(|ui| {
        if let Beside::Talk {
            talk,
            unread,
            close,
        } = beside
        {
            if close && icons::button(ui, Icon::Close, "Close this line", "", false).clicked() {
                out.push(Action::Write(false));
            }
            let (icon, label) = if *talk {
                (Icon::Down, "Hide the conversation")
            } else {
                (Icon::Up, "Show the conversation")
            };
            if !around.silent() {
                let label = match unread {
                    0 => label.to_owned(),
                    n => format!("{label}, {} not read yet", words::replies(n)),
                };
                let r = icons::button(ui, icon, &label, "", false);
                overlay::count(ui, r.rect, unread);
                if r.clicked() {
                    *talk = !*talk;
                }
            }
        }
        if chips > 0 && chips_beside {
            attached(ui, draft, around, out);
            draft.crowded = (ui.available_width() < WORDS + SEND).then_some((chips, line));
            if draft.crowded.is_some() {
                ui.ctx().request_repaint();
            }
        }
        let width = (ui.available_width() - SEND).max(80.0);
        let hint = if ended {
            "The agent session has ended"
        } else if chips > 0 || width < 2.0 * WORDS {
            "Tell the agent what to change"
        } else {
            "Tell the agent what to change. Click something first, and the message is about that."
        };
        let hint = words::keys(ui, hint);
        let rows = draft.text.lines().count().clamp(1, 6);
        // A long text is scrolled in its box, or it would push the model and itself out of a small
        // window.
        let margin = if high > 30.0 { 10 } else { 6 };
        let most = (ui.ctx().content_rect().height() * 0.3).max(2.0 * high);
        let font = egui::TextStyle::Body.resolve(ui.style());
        let text = ui
            .painter()
            .layout(draft.text.clone(), font, t.text, width - 16.0);
        let high_text = text.size().y + 2.0 * f32::from(margin);
        let edit = egui::TextEdit::multiline(&mut draft.text)
            .id(id)
            .hint_text(hint)
            .desired_rows(rows)
            .desired_width(width)
            .margin(egui::Margin::symmetric(8, margin))
            .return_key(egui::KeyboardShortcut::new(
                egui::Modifiers::SHIFT,
                Key::Enter,
            ));
        // egui follows the cursor when it moves, and not when the box around it changes.
        let boxed = (high_text > most).then_some(most);
        if std::mem::replace(&mut draft.boxed, boxed) != boxed {
            draft.follow = 4;
        }
        let follow = draft.follow > 0;
        if follow {
            draft.follow -= 1;
            ui.ctx().request_repaint();
        }
        let field = |ui: &mut Ui| {
            ui.visuals_mut().selection.stroke.color = t.accent;
            let r = ui.add_enabled(!ended, edit);
            let ime = ui.output(|o| o.ime).filter(|_| follow && r.has_focus());
            if let Some(ime) = ime {
                let at_once = egui::style::ScrollAnimation::none();
                ui.scroll_to_rect_animation(ime.cursor_rect, None, at_once);
            }
            r
        };
        let r = if high_text > most {
            let row = egui::Layout::top_down(egui::Align::Min);
            ui.allocate_ui_with_layout(egui::vec2(width, most), row, |ui| {
                let area = egui::ScrollArea::vertical().id_salt("the message");
                area.max_height(most).show(ui, field).inner
            })
            .inner
        } else {
            ui.scope(field).inner
        };
        let r = r.accessible_name("Message to the agent");
        if std::mem::take(&mut draft.focus) {
            r.request_focus();
        }
        let label = RichText::new("Send").color(t.on_accent);
        let button = egui::Button::new(label)
            .fill(t.accent)
            .min_size(egui::vec2(72.0, high));
        let tip = stop
            .as_deref()
            .unwrap_or("Enter sends, Shift+Enter starts a new line");
        let send = ui
            .add_enabled(stop.is_none(), button)
            .on_hover_text(tip)
            .on_disabled_hover_text(tip);
        if stop.is_none() && (send.clicked() || enter) {
            out.push(Action::Send);
        }
    });
    if draft.text.len() > MAX_MESSAGE_TEXT * 7 / 8 {
        let left = MAX_MESSAGE_TEXT as i64 - draft.text.len() as i64;
        let (text, color) = if left >= 0 {
            (format!("{left} characters left"), t.weak)
        } else {
            (format!("{} characters too long", -left), t.error)
        };
        ui.label(RichText::new(text).small().color(color));
    }
}
