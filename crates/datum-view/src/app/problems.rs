//! What went wrong with a build, and what can be done about it.

use datum_view_proto::{BuildState, BuildStatus, Diagnostic};
use egui::{RichText, Ui};

use super::icons::{self, Icon};
use super::theme::tokens;
use super::{words, Action};

/// What the last build has to say: a headline, advice, the diagnostics, raw output.
pub struct Trouble<'a> {
    pub title: String,
    pub advice: String,
    pub list: &'a [Diagnostic],
    pub raw: Option<&'a str>,
    /// Only warnings: the model is fine.
    pub mild: bool,
}

/// Who looks at it.
pub struct Who {
    /// There is no agent that could help.
    pub alone: bool,
    /// They try other values than the source has.
    pub trying: bool,
}

pub fn trouble<'a>(build: &'a BuildStatus, who: &Who) -> Option<Trouble<'a>> {
    let alone = who.alone;
    let still = match build.shown {
        Some(n) => format!("You still see build {n}, drawn grey."),
        None => String::new(),
    };
    let t = |title: String, advice: &str| Trouble {
        title,
        advice: format!("{advice} {still}").trim().to_owned(),
        list: &[],
        raw: None,
        mild: false,
    };
    Some(match &build.state {
        BuildState::Idle | BuildState::Running { .. } => return None,
        BuildState::Done { warnings, .. } if warnings.is_empty() => return None,
        BuildState::Done { warnings, .. } => Trouble {
            title: words::some(warnings.len(), "warning"),
            advice: "The model was built and is up to date.".into(),
            list: warnings,
            raw: None,
            mild: true,
        },
        BuildState::Rejected { diagnostics } => {
            let errors = diagnostics.iter().filter(|d| d.error);
            // A `require` that does not hold has no code. The source is right then; it is the
            // parameters one is just trying out that break it.
            let title = if (alone || who.trying) && errors.clone().all(|d| d.code.is_none()) {
                "These values do not work together".into()
            } else {
                let errors = words::some(errors.count(), "error");
                match who.trying {
                    true => format!("With the values you try the source has {errors}"),
                    false => format!("The source has {errors}"),
                }
            };
            Trouble {
                list: diagnostics,
                ..t(title, "Nothing was built.")
            }
        }
        BuildState::Crashed {
            status,
            stderr_tail,
        } => Trouble {
            raw: Some(stderr_tail),
            ..t(
                format!("The build crashed ({status})"),
                "This is a fault in datum or its geometry kernel, not in your source. Pressing \
                 Reload tries again; undoing the last change usually helps.",
            )
        },
        BuildState::TimedOut { seconds } => t(
            format!("The build was stopped after {}", words::seconds(*seconds)),
            if alone {
                "It took longer than allowed."
            } else {
                "It took longer than allowed. If the design simply is that big, the agent can \
                 start datum with a longer --build-timeout."
            },
        ),
        BuildState::SourceMissing { path } => t(
            "The source file is gone".into(),
            &format!(
                "There is nothing at {path} any more. Bring it back and press Reload{}.",
                if alone {
                    ""
                } else {
                    ", or let the agent open another design"
                }
            ),
        ),
    })
}

/// The whole list as text, for pasting.
fn as_text(t: &Trouble) -> String {
    let mut out = t.title.clone();
    for d in t.list {
        out += "\n\n";
        out += if d.rendered.is_empty() {
            &d.message
        } else {
            d.rendered.trim_end()
        };
    }
    if let Some(raw) = t.raw {
        out += "\n\n";
        out += raw;
    }
    out
}

/// `close`: the panel can be put away.
pub fn show(ui: &mut Ui, trouble: &Trouble, out: &mut Vec<Action>) {
    let t = tokens(ui);
    ui.horizontal(|ui| {
        let color = if trouble.mild { t.warn } else { t.error };
        // The buttons keep their room.
        let room = ui.available_width() - 2.0 * ui.spacing().interact_size.y - 90.0;
        ui.scope(|ui| {
            ui.set_max_width(room.max(100.0));
            let title = RichText::new(&trouble.title).heading().color(color);
            ui.add(egui::Label::new(title).wrap());
        });
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if icons::button(ui, Icon::Close, "Hide this list", "", false).clicked() {
                out.push(Action::ShowProblems(false));
            }
            if (!trouble.list.is_empty() || trouble.raw.is_some())
                && icons::text_button(ui, Icon::Copy, "Copy all", "Copy everything as text", false)
                    .clicked()
            {
                out.push(Action::Copy(as_text(trouble)));
            }
        });
    });
    ui.add(egui::Label::new(RichText::new(&trouble.advice).color(t.weak)).wrap());
    ui.add_space(4.0);
    egui::ScrollArea::vertical()
        .id_salt("problems")
        .auto_shrink([false, true])
        .show(ui, |ui| {
            for (i, d) in trouble.list.iter().enumerate() {
                ui.push_id(i, |ui| diagnostic(ui, d));
            }
            if let Some(raw) = trouble.raw {
                if raw.trim().is_empty() {
                    ui.weak("It wrote nothing before it died.");
                } else {
                    ui.weak("The last lines it wrote:");
                    code(ui, raw.trim_end());
                }
            }
        });
}

/// The rendered text without its first line when that only repeats the message.
fn drawing(d: &Diagnostic) -> &str {
    let all = d.rendered.trim_end();
    match all.split_once('\n') {
        Some((first, rest)) if first.contains(&d.message) => rest,
        _ => all,
    }
}

fn diagnostic(ui: &mut Ui, d: &Diagnostic) {
    let t = tokens(ui);
    ui.horizontal_wrapped(|ui| {
        let color = if d.error { t.error } else { t.warn };
        let code = d
            .code
            .as_deref()
            .unwrap_or(if d.error { "error" } else { "warning" });
        ui.label(RichText::new(code).monospace().color(color));
        if let Some(at) = &d.source {
            ui.label(RichText::new(words::place(at)).monospace().color(t.accent));
        }
        ui.label(RichText::new(&d.message).color(t.strong));
    });
    let drawing = drawing(d);
    if !drawing.is_empty() {
        code(ui, drawing);
    } else if let Some(at) = d.source.as_ref().filter(|s| !s.excerpt.is_empty()) {
        code(ui, &at.excerpt);
    }
    ui.add_space(6.0);
}

fn code(ui: &mut Ui, text: &str) {
    let t = tokens(ui);
    egui::Frame::new()
        .fill(t.well)
        .corner_radius(5)
        .inner_margin(egui::Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            // Lines stay lines, or the carets point at the wrong place.
            egui::ScrollArea::horizontal()
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    let text = RichText::new(text).monospace().color(t.text);
                    ui.add(egui::Label::new(text).extend());
                });
        });
}
