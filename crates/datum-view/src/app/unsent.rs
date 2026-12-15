//! What only this page knows and would be lost with it: the message being written, and those the
//! server has not confirmed. Put away before the page has to start anew, and taken up after.

use datum_view_proto::{MeasureContext, PickContext, ViewerMessage};
use serde::{Deserialize, Serialize};

use super::messages::{Attached, Refused};
use super::toasts::Tone;
use super::ViewerApp;

#[derive(Serialize, Deserialize)]
struct Unsent {
    /// Whose builds the picks are of.
    session: Option<u64>,
    text: String,
    picks: Vec<PickContext>,
    measured: Vec<MeasureContext>,
    outbox: Vec<ViewerMessage>,
    /// With the reasons.
    refused: Vec<(ViewerMessage, String)>,
}

impl ViewerApp {
    /// All of it as a text for [`Self::take_up`]; `None` when there is nothing to lose.
    pub fn unsent(&mut self) -> Option<String> {
        self.date_back();
        let picks = match self.draft.is_free() {
            true => vec![],
            false => self.draft.picks(&self.selection),
        };
        let measured = self.draft.measured.iter().map(|a| a.context.clone());
        let refused = self.refused.iter();
        let unsent = Unsent {
            session: self.session,
            text: self.draft.text.clone(),
            picks,
            measured: measured.collect(),
            outbox: self.outbox.clone(),
            refused: refused
                .map(|r| (r.message.clone(), r.why.clone()))
                .collect(),
        };
        let nothing = self.draft.is_free() && self.outbox.is_empty() && self.refused.is_empty();
        serde_json::to_string(&unsent).ok().filter(|_| !nothing)
    }

    /// The words of the message being written.
    pub fn written(&self) -> &str {
        self.draft.text.trim()
    }

    /// Go on where the page before this one had to stop.
    pub fn take_up(&mut self, unsent: &str) {
        // One of another version of datum is no use.
        let Ok(unsent) = serde_json::from_str::<Unsent>(unsent) else {
            return;
        };
        self.session = unsent.session;
        self.draft.text = unsent.text;
        self.draft.kept = unsent.picks;
        self.draft.measured = (unsent.measured.into_iter()).map(Attached::alone).collect();
        self.outbox = unsent.outbox;
        self.refused = (unsent.refused.into_iter())
            .map(|(message, why)| Refused { message, why })
            .collect();
        if !self.draft.is_free() {
            let text = "The viewer had to start again. What you were writing is still here.";
            self.toasts.add(self.now, Tone::Info, text);
        }
    }
}
