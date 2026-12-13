//! Pushing the user's messages into the agent's session (Claude Code "channels").
//!
//! A pushed message counts as delivered, so it must not be pushed into nothing. But a server
//! cannot tell whether a push arrives: Claude Code drops channel notifications without a word
//! when the session was not started with channels on, when the organisation forbids them, or
//! when the connection speaks a protocol revision that cannot carry them, and other clients
//! ignore the method. Nothing in the handshake says which case it is.
//!
//! So the agent proves it:
//!
//! ```text
//! NOTICE  a message waits and nobody is in `inbox`
//!         → push a notice "a message is waiting, call inbox with push_code = 7f3a"
//!         the message itself stays queued: `inbox` gives it, with the code or without
//! PUSH    `inbox` was called with the code, which only the notice carries: pushes arrive
//!         → every message goes out as a channel event and is delivered by that
//! ```
//!
//! A client that declares the channel capability itself starts in PUSH. The way back to
//! NOTICE is a push that could not be written: its message returns to the queue.

use std::sync::Arc;
use std::time::Duration;

use datum_view_proto::{AgentLink, MessageState};
use rmcp::model::{ClientCapabilities, CustomNotification, ServerNotification};
use rmcp::service::{Peer, RoleServer};
use serde_json::{json, Value};
use tokio::sync::watch;

use super::tools;
use crate::serve::SessionHandle;

/// The capability both sides name.
pub const CAPABILITY: &str = "claude/channel";
const NOTIFICATION: &str = "notifications/claude/channel";

/// How often to look for a message nobody picks up. The session has no signal for "a message
/// was queued" while pushing is off.
const LOOK_EVERY: Duration = Duration::from_millis(500);

/// Whether pushes are known to arrive in this session.
pub struct Push {
    code: String,
    proven: watch::Sender<bool>,
}

impl Push {
    pub fn new() -> Self {
        // Not a secret: it only has to be something no agent writes by itself.
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.subsec_nanos());
        Push {
            code: format!("{:04x}", (now ^ std::process::id().rotate_left(7)) & 0xffff),
            proven: watch::Sender::new(false),
        }
    }

    pub fn proven(&self) -> bool {
        *self.proven.borrow()
    }

    /// Whether `code` is the one the notices carry.
    pub fn matches(&self, code: &str) -> bool {
        code.trim().eq_ignore_ascii_case(&self.code)
    }

    /// The agent gave the code back: pushes arrive.
    pub fn prove(&self) {
        self.proven.send_replace(true);
    }

    /// A client that says it listens for channel events needs no proof.
    pub fn declared(&self, client: &ClientCapabilities) {
        if client
            .experimental
            .as_ref()
            .is_some_and(|e| e.contains_key(CAPABILITY))
        {
            self.prove();
        }
    }
}

fn event(content: String, meta: Value) -> ServerNotification {
    ServerNotification::CustomNotification(CustomNotification::new(
        NOTIFICATION,
        Some(json!({"content": content, "meta": meta})),
    ))
}

/// Carry messages to the agent for as long as the session and the connection live.
pub async fn run(handle: SessionHandle, peer: Peer<RoleServer>, push: Arc<Push>) {
    loop {
        if !push.proven() && !notices(&handle, &peer, &push).await {
            return;
        }
        if handle.set_agent_push(true).await.is_err() {
            return;
        }
        tracing::info!("messages are pushed into the agent's session from now on");
        while let Some(next) = handle.next_push().await {
            let id = next.record.id;
            let now = handle.scene().await.map(|s| s.generation);
            let text = tools::message_text(&next.record, now);
            // Only strings, and only identifiers as keys: the client drops anything else.
            let meta = json!({
                "kind": "message",
                "message_id": id.to_string(),
            });
            if let Err(e) = peer.send_notification(event(text, meta)).await {
                tracing::warn!(message = id, error = %e, "a push could not be written");
                // Dropping `next` puts the message back into the queue.
                break;
            }
            tracing::info!(message = id, "pushed");
            next.delivered();
        }
        // The session has ended, or the connection has: `inbox` is what is left.
        push.proven.send_replace(false);
        if handle.set_agent_push(false).await.is_err() || peer.is_transport_closed() {
            return;
        }
    }
}

/// Tell the agent about messages nobody picks up, until it proves that this arrives. `false`:
/// the session or the connection is over.
async fn notices(handle: &SessionHandle, peer: &Peer<RoleServer>, push: &Push) -> bool {
    let mut proven = push.proven.subscribe();
    let mut tick = tokio::time::interval(LOOK_EVERY);
    // The newest message seen waiting, and the newest one a notice went out for.
    let (mut seen, mut told) = (0, 0);
    loop {
        tokio::select! {
            on = proven.wait_for(|on| *on) => return on.is_ok(),
            _ = tick.tick() => {}
        }
        let Ok(status) = handle.status().await else {
            return false;
        };
        if status.queued == 0 || status.link == AgentLink::Polling {
            continue;
        }
        let Ok(messages) = handle.messages().await else {
            return false;
        };
        let waiting = messages.iter().filter(|m| m.state == MessageState::Queued);
        let Some(newest) = waiting.clone().map(|m| m.id).max() else {
            continue;
        };
        // One more look before speaking up: the agent may be between two calls of `inbox`.
        if newest <= told || newest != seen {
            seen = newest;
            continue;
        }
        let count = waiting.count();
        let text = format!(
            "The user wrote {} in the datum viewer. Call inbox with push_code = \"{}\" to read \
             {}. From then on messages arrive here in full.",
            if count == 1 {
                "a message".to_string()
            } else {
                format!("{count} messages")
            },
            push.code,
            if count == 1 { "it" } else { "them" },
        );
        let meta = json!({"kind": "notice", "push_code": push.code});
        if let Err(e) = peer.send_notification(event(text, meta)).await {
            tracing::warn!(error = %e, "a notice could not be written");
            return false;
        }
        tracing::info!(message = newest, "noticed: a message waits");
        told = newest;
    }
}
