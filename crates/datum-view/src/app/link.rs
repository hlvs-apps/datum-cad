//! The connection to the server: dialling, the version handshake, trying again.

use std::collections::BTreeSet;
use std::ops::ControlFlow;
use std::sync::mpsc::{channel, Receiver};
use std::sync::Arc;

use datum_view_proto::{
    Arrived, Assembler, ChunkId, ClientMsg, Early, ProtoError, Scene, ServerMsg, Shape,
    PROTO_VERSION,
};

/// What arrives on a socket.
#[derive(Debug)]
pub enum WireEvent {
    Opened,
    Text(String),
    Binary(Vec<u8>),
    /// Closed or failed, with the reason if there is one.
    Closed(String),
}

/// One open (or opening) WebSocket. Dropping it closes it.
pub trait Wire {
    fn send(&mut self, text: String);
    fn poll(&mut self) -> Option<WireEvent>;
}

/// Opens a socket to an address; `ctx` is woken when something arrives.
pub type Dial = Box<dyn FnMut(&str, &egui::Context) -> Result<Box<dyn Wire>, String>>;

/// The real thing, in the browser and natively.
pub fn dial() -> Dial {
    Box::new(|url, ctx| {
        let (tx, rx) = channel();
        let ctx = ctx.clone();
        let options = ewebsock::Options {
            // A body is one frame, and there may be big ones. The browser has no limit; natively
            // the WebSocket library still stops at 64 MiB a message.
            max_incoming_frame_size: usize::MAX,
            ..Default::default()
        };
        let sender = ewebsock::ws_connect(
            url.to_owned(),
            options,
            Box::new(move |event| {
                let gone = tx.send(event).is_err();
                // Only after the event is there to be found.
                ctx.request_repaint();
                if gone {
                    ControlFlow::Break(())
                } else {
                    ControlFlow::Continue(())
                }
            }),
        )?;
        Ok(Box::new(Socket { sender, rx }) as Box<dyn Wire>)
    })
}

struct Socket {
    sender: ewebsock::WsSender,
    rx: Receiver<ewebsock::WsEvent>,
}

impl Wire for Socket {
    fn send(&mut self, text: String) {
        self.sender.send(ewebsock::WsMessage::Text(text));
    }

    fn poll(&mut self) -> Option<WireEvent> {
        use ewebsock::{WsEvent, WsMessage};
        loop {
            return Some(match self.rx.try_recv().ok()? {
                WsEvent::Opened => WireEvent::Opened,
                WsEvent::Message(WsMessage::Text(t)) => WireEvent::Text(t),
                WsEvent::Message(WsMessage::Binary(b)) => WireEvent::Binary(b),
                WsEvent::Message(_) => continue,
                WsEvent::Error(why) => WireEvent::Closed(why),
                WsEvent::Closed => WireEvent::Closed(String::new()),
            });
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LinkState {
    /// Dialling, or waiting for the server's hello.
    Connecting {
        since: f64,
    },
    Online,
    /// Lost or never reached; the next try is at `until`.
    Waiting {
        until: f64,
    },
    /// The server speaks another protocol. Final: only a reload helps.
    Outdated,
}

#[derive(Debug)]
pub enum LinkEvent {
    /// The server said hello; its whole state follows.
    Online,
    Msg(Box<ServerMsg>),
    Scene(Arc<Scene>),
    /// [`Arrived::Early`]
    Early {
        generation: u64,
        body: Early,
        shape: Box<Shape>,
    },
    Lost,
    /// A frame that makes no sense although the versions agree.
    Garbage(String),
}

pub struct Link {
    url: String,
    dial: Dial,
    wire: Option<Box<dyn Wire>>,
    pub state: LinkState,
    /// Tries since the server was last heard.
    pub tries: u32,
    /// Whether a hello was ever received.
    pub ever_online: bool,
    /// Why the last try failed, if the system said.
    pub why: String,
    scenes: Assembler,
    /// The last build this connection told of.
    build: u64,
    /// What the server was asked to send again since then: a chunk, or the words about them.
    asked: BTreeSet<Option<ChunkId>>,
}

/// Seconds to wait before try `n` (from 0).
fn pause(n: u32) -> f64 {
    (0.5 * f64::from(1 << n.min(5))).min(10.0)
}

impl Link {
    pub fn new(url: String, dial: Dial) -> Self {
        Link {
            url,
            dial,
            wire: None,
            state: LinkState::Waiting { until: 0.0 },
            tries: 0,
            ever_online: false,
            why: String::new(),
            scenes: Assembler::default(),
            build: 0,
            asked: BTreeSet::new(),
        }
    }

    pub fn online(&self) -> bool {
        self.state == LinkState::Online
    }

    /// Whether the message went out. It did not when there is no connection.
    pub fn send(&mut self, msg: &ClientMsg) -> bool {
        if !self.online() {
            return false;
        }
        self.write(msg)
    }

    fn write(&mut self, msg: &ClientMsg) -> bool {
        match (&mut self.wire, serde_json::to_string(msg)) {
            (Some(w), Ok(text)) => {
                w.send(text);
                true
            }
            _ => false,
        }
    }

    pub fn retry_now(&mut self) {
        if let LinkState::Waiting { until } = &mut self.state {
            *until = 0.0;
        }
    }

    /// Dial when it is time, and take in everything that arrived.
    pub fn poll(&mut self, ctx: &egui::Context, now: f64) -> Vec<LinkEvent> {
        let mut out = Vec::new();
        if let LinkState::Waiting { until } = self.state {
            if now < until {
                // The countdown on screen ticks.
                ctx.request_repaint_after_secs((until - now).min(0.5) as f32);
                return out;
            }
            match (self.dial)(&self.url, ctx) {
                Ok(w) => {
                    self.wire = Some(w);
                    self.state = LinkState::Connecting { since: now };
                }
                Err(why) => self.lost(now, why, &mut out),
            }
        }
        while let Some(event) = self.wire.as_mut().and_then(|w| w.poll()) {
            match event {
                WireEvent::Opened => {
                    let holds = self.scenes.holds();
                    self.write(&ClientMsg::Hello {
                        proto: PROTO_VERSION,
                        holds,
                    });
                }
                WireEvent::Text(text) => self.text(&text, &mut out),
                WireEvent::Binary(bytes) => match self.scenes.take(bytes) {
                    Ok(None) => {}
                    Ok(Some(Arrived::Scene(scene))) => out.push(LinkEvent::Scene(scene)),
                    Ok(Some(Arrived::Early {
                        generation,
                        body,
                        shape,
                    })) => out.push(LinkEvent::Early {
                        generation,
                        body,
                        shape,
                    }),
                    Err(ProtoError::Version { .. }) => self.outdated(),
                    Err(e) => self.unusable(&e, &mut out),
                },
                WireEvent::Closed(why) => self.lost(now, why, &mut out),
            }
        }
        out
    }

    fn text(&mut self, text: &str, out: &mut Vec<LinkEvent>) {
        match serde_json::from_str::<ServerMsg>(text) {
            Ok(ServerMsg::Hello { proto, .. }) if proto != PROTO_VERSION => self.outdated(),
            Ok(msg) => {
                // A later hello only says that another design was opened.
                if matches!(msg, ServerMsg::Hello { .. }) && !self.online() {
                    self.state = LinkState::Online;
                    self.tries = 0;
                    self.ever_online = true;
                    out.push(LinkEvent::Online);
                }
                if let ServerMsg::Build(b) = &msg {
                    if self.build != b.generation {
                        self.build = b.generation;
                        self.asked.clear();
                    }
                    if b.shown.is_none() {
                        // Another design. Here and not when the app has heard of it: the scene of
                        // the new one may have come right behind this.
                        self.scenes.stop();
                    }
                }
                out.push(LinkEvent::Msg(Box::new(msg)));
            }
            // A server that cannot even say hello so that we understand is another version.
            Err(_) if !self.online() => self.outdated(),
            Err(e) => out.push(LinkEvent::Garbage(e.to_string())),
        }
    }

    /// Nothing can be done with a frame of a scene. The server believes that it is held here, so it
    /// is told, and sends once more what is missing. What is wrong again in the same build stays
    /// wrong: then the user is told instead, and the next build brings what this one lacked.
    fn unusable(&mut self, why: &ProtoError, out: &mut Vec<LinkEvent>) {
        let chunks = self.scenes.unusable();
        let mut again = chunks.is_empty() && self.asked.insert(None);
        for id in &chunks {
            again |= self.asked.insert(Some(*id));
        }
        self.write(&ClientMsg::Unusable { chunks, again });
        if !again {
            out.push(LinkEvent::Garbage(why.to_string()));
        }
    }

    fn outdated(&mut self) {
        self.state = LinkState::Outdated;
        self.wire = None;
    }

    fn lost(&mut self, now: f64, why: String, out: &mut Vec<LinkEvent>) {
        if self.online() {
            out.push(LinkEvent::Lost);
        }
        self.wire = None;
        self.scenes.stop();
        self.asked.clear();
        self.why = why;
        self.state = LinkState::Waiting {
            until: now + pause(self.tries),
        };
        self.tries += 1;
    }
}
