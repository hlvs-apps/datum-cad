//! The user's messages on their way to the agent.
//!
//! ```text
//!  QUEUED ──claim──► (claimed) ──settle──► DELIVERED ──reply──► ANSWERED
//!     ▲                  │                      │
//!     ├─────unclaim──────┘                      │   the transport or the caller was gone
//!     └─────requeue────────────────────────────-┘   the caller cancelled: it ignores the answer
//! ```
//!
//! Pushing and the inbox both go through `claim`, and only an unclaimed queued message can be
//! claimed: that one transition is why no message is delivered twice.

use std::collections::BTreeMap;

use datum_view_proto::{MessageRecord, MessageState, ViewerMessage, MAX_MESSAGE_TEXT};

use super::handle::{SessionError, Unread};

#[derive(Default)]
pub(super) struct Messages {
    /// Message `id` is at `id - 1`.
    all: Vec<Entry>,
    by_client_id: BTreeMap<String, u64>,
}

struct Entry {
    record: MessageRecord,
    claimed: bool,
}

pub(super) enum Accepted {
    New(MessageRecord),
    /// Sent before (a double click, a reconnect): nothing happened.
    Repeat(MessageRecord),
}

impl Messages {
    /// Take a message in as it is. Its picks stay what the user saw; `shown` is the scene now
    /// on screen, noted when it is another one.
    pub fn accept(
        &mut self,
        message: ViewerMessage,
        shown: Option<u64>,
    ) -> Result<Accepted, String> {
        if let Some(entry) = self
            .by_client_id
            .get(&message.client_id)
            .and_then(|id| self.find(*id))
        {
            return Ok(Accepted::Repeat(entry.record.clone()));
        }
        if message.text.len() > MAX_MESSAGE_TEXT {
            return Err(format!(
                "the text has {} bytes, at most {MAX_MESSAGE_TEXT} are allowed",
                message.text.len()
            ));
        }
        // The values from the parameter panel say all there is to say.
        if message.text.trim().is_empty() && message.parameters.is_empty() {
            return Err("the text is empty".into());
        }
        let id = self.all.len() as u64 + 1;
        self.by_client_id.insert(message.client_id.clone(), id);
        let record = MessageRecord {
            id,
            sent_at_generation: shown
                .filter(|now| message.picks.iter().any(|pick| pick.generation != *now)),
            message,
            state: MessageState::Queued,
            replies: Vec::new(),
        };
        self.all.push(Entry {
            record: record.clone(),
            claimed: false,
        });
        Ok(Accepted::New(record))
    }

    /// Take up to `most` waiting messages, oldest first, as they will be once delivered.
    pub fn claim(&mut self, most: usize) -> Vec<MessageRecord> {
        self.all
            .iter_mut()
            .filter(|e| e.record.state == MessageState::Queued && !e.claimed)
            .take(most)
            .map(|e| {
                e.claimed = true;
                let mut record = e.record.clone();
                record.state = MessageState::Delivered;
                record
            })
            .collect()
    }

    /// The claimed messages arrived. Returns those that changed.
    pub fn settle(&mut self, ids: &[u64]) -> Vec<MessageRecord> {
        let mut changed = Vec::new();
        for id in ids {
            let Some(entry) = self.find_mut(*id) else {
                continue;
            };
            entry.claimed = false;
            if entry.record.state == MessageState::Queued {
                entry.record.state = MessageState::Delivered;
                changed.push(entry.record.clone());
            }
        }
        changed
    }

    /// The claimed messages did not arrive: they wait again.
    pub fn unclaim(&mut self, ids: &[u64]) {
        for id in ids {
            if let Some(entry) = self.find_mut(*id) {
                entry.claimed = false;
            }
        }
    }

    /// The answer these went out with is ignored: they wait again. Returns those that changed.
    pub fn requeue(&mut self, ids: &[u64]) -> Vec<MessageRecord> {
        let mut changed = Vec::new();
        for id in ids {
            let Some(entry) = self.find_mut(*id) else {
                continue;
            };
            // An answered one did arrive.
            if entry.record.state == MessageState::Delivered {
                entry.record.state = MessageState::Queued;
                changed.push(entry.record.clone());
            }
        }
        changed
    }

    /// One that nobody has read cannot be answered: that would take it out of the queue unseen.
    /// A claimed one is on its way, so whoever answers it has it.
    pub fn reply(&mut self, id: u64, text: String) -> Result<MessageRecord, SessionError> {
        let entry = self.find_mut(id).ok_or(SessionError::NoSuchMessage(id))?;
        if entry.record.state == MessageState::Queued && !entry.claimed {
            return Err(SessionError::Unread(id));
        }
        entry.record.replies.push(text);
        entry.record.state = MessageState::Answered;
        Ok(entry.record.clone())
    }

    /// The id of the last one, 0 without any.
    pub fn newest(&self) -> u64 {
        self.all.len() as u64
    }

    pub fn all(&self) -> Vec<MessageRecord> {
        self.all.iter().map(|e| e.record.clone()).collect()
    }

    /// Whether a message that waits for an answer is about build `generation`.
    pub fn need(&self, generation: u64) -> bool {
        (self.all.iter())
            .filter(|e| e.record.state != MessageState::Answered)
            .any(|e| e.record.message.builds().any(|g| g == generation))
    }

    /// Whether the user looked at build `generation` when they sent one of those.
    pub fn looked_at(&self, generation: u64) -> bool {
        (self.all.iter())
            .filter(|e| e.record.state != MessageState::Answered)
            .any(|e| e.record.message.view.generation == generation)
    }

    /// The messages nobody has taken yet.
    pub fn unread(&self) -> Unread {
        let mut unread = Unread::default();
        for e in &self.all {
            if e.record.state == MessageState::Queued && !e.claimed {
                unread.count += 1;
                unread.newest = e.record.id;
            }
        }
        unread
    }

    /// How many no agent has.
    pub fn queued(&self) -> usize {
        self.all
            .iter()
            .filter(|e| e.record.state == MessageState::Queued)
            .count()
    }

    fn find(&self, id: u64) -> Option<&Entry> {
        self.all.get(usize::try_from(id).ok()?.checked_sub(1)?)
    }

    fn find_mut(&mut self, id: u64) -> Option<&mut Entry> {
        self.all.get_mut(usize::try_from(id).ok()?.checked_sub(1)?)
    }
}
