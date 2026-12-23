//! The browser's side: the page at `/` and one WebSocket per tab at `/ws`.

use std::collections::BTreeMap;
use std::convert::Infallible;
use std::io::Write;
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use axum::body::Bytes;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::{header, HeaderMap, HeaderName, StatusCode, Uri};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::serve::ListenerExt;
use axum::Router;
use datum_view_proto::{
    AgentLink, ChunkId, ClientMsg, Query, QueryError, ServerMsg, MAX_CLIENT_FRAME, PROTO_VERSION,
};
use futures_util::stream::{SplitSink, SplitStream};
use futures_util::{SinkExt, StreamExt};
use tokio::net::TcpListener;
use tokio::sync::{mpsc, oneshot, Semaphore};
use tokio::task::{AbortHandle, JoinHandle, JoinSet};

use super::handle::{SessionError, SessionHandle};
use super::outbox::{Frame, Outbox};
use super::session::{hello, Tab};
use crate::web_assets;

/// Frames above this end the connection: they are not even read. Between
/// [`MAX_CLIENT_FRAME`] and this one, the tab is told and stays connected.
pub(super) const HARD_LIMIT: usize = 4 * MAX_CLIENT_FRAME;

/// How many exact questions of one tab may be open. Far more than a user measures, since the
/// viewer asks for all of it at once when it connects again.
pub(super) const MOST_QUESTIONS: usize = 1000;

/// How long a tab that is being hung up on may take to read why.
const LAST_WORDS: Duration = Duration::from_secs(2);

pub(super) struct HttpServer {
    stop: oneshot::Sender<()>,
    task: JoinHandle<()>,
    /// Ends when the last tab task has.
    tabs: mpsc::Receiver<Infallible>,
}

impl HttpServer {
    pub fn start(listener: TcpListener, session: SessionHandle) -> Self {
        let (stop, stopped) = oneshot::channel::<()>();
        let (alive, tabs) = mpsc::channel(1);
        let app = Router::new()
            .route("/ws", get(upgrade))
            .fallback(asset)
            .with_state((session, alive));
        // A scene is many frames in a row, most of them small. Each would wait for the browser's
        // system to confirm the one before.
        let listener = listener.tap_io(|tcp| {
            if let Err(e) = tcp.set_nodelay(true) {
                tracing::warn!(error = %e, "small frames will be slow");
            }
        });
        let server = axum::serve(listener, app).with_graceful_shutdown(async {
            let _ = stopped.await;
        });
        let task = tokio::spawn(async move {
            if let Err(e) = server.await {
                tracing::error!(error = %e, "the web server failed");
            }
        });
        HttpServer { stop, task, tabs }
    }

    /// Take no more connections and let the open ones finish, for `patience` at most.
    pub async fn stop(mut self, patience: Duration) {
        let _ = self.stop.send(());
        let finished = tokio::time::timeout(patience, async {
            let _ = (&mut self.task).await;
            self.tabs.recv().await;
        });
        if finished.await.is_err() {
            tracing::warn!("a tab did not take its last messages");
            self.task.abort();
        }
    }
}

type Shared = (SessionHandle, mpsc::Sender<Infallible>);

/// A file of the page. The browser may keep it but asks every time whether it is still the one:
/// an old viewer would speak the old protocol to a newer server.
async fn asset(uri: Uri, asked: HeaderMap) -> Response {
    let Some((mime, bytes)) = web_assets::asset(uri.path().trim_start_matches('/')) else {
        return (StatusCode::NOT_FOUND, "not found").into_response();
    };
    let etag = format!("\"{}\"", web_assets::asset_etag());
    let known = listed(&asked, header::IF_NONE_MATCH)
        .any(|tag| tag == "*" || tag.trim_start_matches("W/") == etag);
    let same = [
        (header::CACHE_CONTROL, "no-cache".to_string()),
        (header::ETAG, etag),
        (header::VARY, "Accept-Encoding".to_string()),
    ];
    if known {
        return (StatusCode::NOT_MODIFIED, same).into_response();
    }
    let head = (same, [(header::CONTENT_TYPE, mime)]);
    if mime == "application/wasm" && listed(&asked, header::ACCEPT_ENCODING).any(takes_gzip) {
        if let Ok(Some(small)) = tokio::task::spawn_blocking(move || gzipped(bytes)).await {
            return (head, [(header::CONTENT_ENCODING, "gzip")], small).into_response();
        }
    }
    (head, bytes).into_response()
}

/// The entries of a comma-separated request header.
fn listed(headers: &HeaderMap, name: HeaderName) -> impl Iterator<Item = &str> {
    let values = headers.get_all(name).into_iter();
    values
        .filter_map(|v| v.to_str().ok())
        .flat_map(|v| v.split(','))
        .map(str::trim)
}

/// `gzip` or `gzip;q=0.8`, but not `gzip;q=0`, which forbids it.
fn takes_gzip(entry: &str) -> bool {
    let (coding, rest) = entry.split_once(';').unwrap_or((entry, ""));
    let weight = rest.trim().strip_prefix("q=").map(str::parse::<f32>);
    coding.trim() == "gzip" && weight != Some(Ok(0.0))
}

/// The viewer's module, the only big file, compressed once per process. The fastest level: for
/// 8.1 MB it takes 46 ms and leaves 3.3 MB, the default one 636 ms and 2.7 MB (release build,
/// 2026-12-13), and on this machine nobody gains from waiting.
fn gzipped(module: &'static [u8]) -> Option<Bytes> {
    static SMALL: OnceLock<Option<Bytes>> = OnceLock::new();
    let compress = || {
        let mut out = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::fast());
        out.write_all(module).ok()?;
        out.finish().ok().map(Bytes::from)
    };
    SMALL.get_or_init(compress).clone()
}

async fn upgrade(
    ws: WebSocketUpgrade,
    State((session, alive)): State<Shared>,
) -> impl IntoResponse {
    ws.max_message_size(HARD_LIMIT)
        .max_frame_size(HARD_LIMIT)
        .on_upgrade(move |socket| async move {
            tab(socket, session).await;
            drop(alive);
        })
}

/// One connection, until the tab or the session is gone.
async fn tab(socket: WebSocket, session: SessionHandle) {
    let (mut sink, mut stream) = socket.split();
    let holds = match greet(&mut stream).await {
        Ok(holds) => holds,
        Err(farewell) => {
            for msg in farewell {
                let _ = send(&mut sink, Frame::Text(Box::new(msg))).await;
            }
            let _ = sink.close().await;
            return;
        }
    };
    let Ok(tab) = session.attach(holds).await else {
        let link = AgentLink::Ended;
        let _ = send(&mut sink, Frame::Text(Box::new(ServerMsg::Agent { link }))).await;
        let _ = sink.close().await;
        return;
    };
    let outbox = &*tab.outbox;
    let write = async {
        while let Some(frame) = outbox.next().await {
            if send(&mut sink, frame).await.is_err() {
                return;
            }
        }
        let _ = sink.close().await;
    };
    let mut write = std::pin::pin!(write);
    let hang_up = tokio::select! {
        () = &mut write => return,
        hang_up = read(&session, &tab, &mut stream) => hang_up,
    };
    if hang_up {
        outbox.put(|w| w.closed = true);
        let _ = tokio::time::timeout(LAST_WORDS, write).await;
    }
}

/// The first frame must be a `Hello` of our protocol. The chunks the tab holds, or what to say
/// before hanging up.
async fn greet(stream: &mut SplitStream<WebSocket>) -> Result<Vec<ChunkId>, Vec<ServerMsg>> {
    let first = loop {
        match stream.next().await {
            Some(Ok(Message::Text(text))) => break serde_json::from_str(&text),
            Some(Ok(Message::Ping(_) | Message::Pong(_))) => {}
            _ => return Err(Vec::new()),
        }
    };
    match first {
        Ok(ClientMsg::Hello { proto, holds }) if proto == PROTO_VERSION => Ok(holds),
        // Another version may spell everything but `Hello` differently, so it gets only that
        // and shows "reload the page".
        Ok(ClientMsg::Hello { proto, .. }) => {
            tracing::warn!(theirs = proto, ours = PROTO_VERSION, "protocol mismatch");
            Err(vec![hello(String::new(), 0)])
        }
        _ => Err(vec![
            hello(String::new(), 0),
            ServerMsg::Failed {
                what: "connection".into(),
                why: "the first frame must be a hello".into(),
            },
        ]),
    }
}

/// The exact questions of one tab. They go with it: the worker skips what nobody waits for.
struct Questions {
    open: JoinSet<()>,
    /// By the page's number.
    by_request: BTreeMap<u64, AbortHandle>,
    room: Arc<Semaphore>,
}

impl Questions {
    fn new() -> Self {
        Questions {
            open: JoinSet::new(),
            by_request: BTreeMap::new(),
            room: Arc::new(Semaphore::new(MOST_QUESTIONS)),
        }
    }

    /// Takes as long as the kernel does, so the tab's next frames must not wait for it.
    fn ask(
        &mut self,
        session: &SessionHandle,
        outbox: &Arc<Outbox>,
        request: u64,
        generation: u64,
        query: Query,
    ) {
        while self.open.try_join_next().is_some() {}
        self.by_request.retain(|_, task| !task.is_finished());
        let Ok(place) = self.room.clone().try_acquire_owned() else {
            let why = format!(
                "{MOST_QUESTIONS} questions of this page are still open; ask again when some are \
                 answered"
            );
            let result = Err(QueryError::Kernel { why });
            return outbox.event(ServerMsg::Answer { request, result });
        };
        let answer = session.query(Some(generation), query);
        let outbox = outbox.clone();
        let task = self.open.spawn(async move {
            let result = answer.await.map(|a| a.answer);
            // Whoever has the answer may ask the next one.
            drop(place);
            outbox.event(ServerMsg::Answer { request, result });
        });
        self.by_request.insert(request, task);
    }

    fn cancel(&mut self, request: u64) {
        if let Some(task) = self.by_request.remove(&request) {
            task.abort();
        }
    }
}

/// Take the tab's frames until it is gone (`false`) or must be hung up on (`true`).
async fn read(session: &SessionHandle, tab: &Tab, stream: &mut SplitStream<WebSocket>) -> bool {
    let outbox = &tab.outbox;
    let mut questions = Questions::new();
    loop {
        let text = match stream.next().await {
            None | Some(Ok(Message::Close(_))) => return false,
            Some(Ok(Message::Text(text))) => text,
            Some(Ok(Message::Ping(_) | Message::Pong(_))) => continue,
            Some(Ok(Message::Binary(_))) => {
                outbox.failed("frame", "binary frames are not understood".into());
                continue;
            }
            Some(Err(e)) => {
                // Too big to read, or the connection broke; then nobody reads this.
                outbox.failed("frame", e.to_string());
                return true;
            }
        };
        if text.len() > MAX_CLIENT_FRAME {
            outbox.failed(
                "frame",
                format!(
                    "it has {} bytes, at most {MAX_CLIENT_FRAME} are allowed",
                    text.len()
                ),
            );
            continue;
        }
        match serde_json::from_str::<ClientMsg>(&text) {
            Ok(msg) => react(session, tab, &mut questions, msg).await,
            Err(e) => outbox.failed("frame", format!("it is not understood: {e}")),
        }
    }
}

async fn react(session: &SessionHandle, tab: &Tab, questions: &mut Questions, msg: ClientMsg) {
    let outbox = &tab.outbox;
    let failed = |what: &str, e: SessionError| outbox.failed(what, e.to_string());
    match msg {
        // Only the first one counts.
        ClientMsg::Hello { .. } => {}
        ClientMsg::Reload => {
            if let Err(e) = session.reload().await {
                failed("reload", e);
            }
        }
        // What became of it the session itself tells. A record written into the outbox here
        // could be overtaken by "delivered" and then undo it on screen.
        ClientMsg::Send(message) => {
            let client_id = message.client_id.clone();
            if let Err(e) = session.send_message(message).await {
                let why = e.to_string();
                tracing::warn!(client_id, why, "message refused");
                outbox.event(ServerMsg::Refused { client_id, why });
            }
        }
        ClientMsg::RefersTo { builds } => tab.refers_to(builds),
        ClientMsg::Unusable { chunks, again } => tab.unusable(chunks, again),
        ClientMsg::Query {
            request,
            generation,
            query,
        } => questions.ask(session, outbox, request, generation, query),
        ClientMsg::Cancel { request } => questions.cancel(request),
        // The refused rows carry their reasons; there is no need to say it twice.
        ClientMsg::SetParams { pins, live, edited } => {
            if let Err(e) = tab.set_params(pins, live, edited).await {
                tracing::info!(why = %e, "parameters refused");
            }
        }
        ClientMsg::ResetParams => {
            if let Err(e) = tab.set_params(Default::default(), false, None).await {
                failed("parameters", e);
            }
        }
        // All tabs hear of a saved wrapper, only this one of a failure. It takes as long as the
        // compiler does, so it runs beside the connection, and to its end without the tab.
        ClientMsg::SaveParams => {
            let (saved, outbox) = (session.save_params(), outbox.clone());
            tokio::spawn(async move {
                if let Err(e) = saved.await {
                    outbox.failed("save", e.to_string());
                }
            });
        }
    }
}

async fn send(sink: &mut SplitSink<WebSocket, Message>, frame: Frame) -> Result<(), ()> {
    let message = match frame {
        Frame::Binary(bytes) => Message::Binary(bytes),
        Frame::Text(msg) => match serde_json::to_string(&msg) {
            Ok(text) => Message::Text(text.into()),
            Err(e) => {
                tracing::error!(error = %e, "a message could not be written as JSON");
                return Ok(());
            }
        },
    };
    sink.send(message).await.map_err(|_| ())
}
