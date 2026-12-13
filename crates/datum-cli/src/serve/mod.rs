//! The viewer server: one SESSION shows one design in the browser and carries the user's
//! messages to the agent and back.
//!
//! ```text
//!  agent tools (mcp/) ─┐                         ┌─ build child   (one slot, one per generation)
//!  `datum configure`  ─┼─► SessionHandle ─► ACTOR┤
//!  browser tabs (/ws) ─┘    (commands)           └─ query child   (one per generation, on demand)
//! ```
//!
//! All state lives in one actor task (`session.rs`) and changes only there, so the two
//! promises of the session hold by construction: a message's picks are what the user saw when
//! they clicked, and every message reaches the agent at most once, pushed or pulled. Everyone
//! else holds a [`SessionHandle`] and sends commands.
//!
//! The geometry kernel never runs in this process: builds and exact queries are children
//! (`crate::display::protocol`), so a crash or a hang in it is one failed build.
//!
//! The session writes nothing to stdout: for `datum mcp` that is the protocol's channel. The
//! log goes to a file ([`log_to_file`]).

// The agent's side (`mcp/`) uses the rest of the handle as it lands on this branch.
#![allow(dead_code)]

mod build;
mod child;
mod handle;
mod host;
mod http;
mod layout;
mod log;
mod messages;
mod outbox;
mod panel;
mod query;
mod render;
mod session;
#[cfg(all(test, unix))]
mod tests;
mod workdir;

use std::net::{Ipv4Addr, SocketAddr};
use std::path::PathBuf;
use std::time::Duration;

#[allow(unused_imports)] // `mcp/` again.
pub use handle::{
    Answered, CameraRequest, LayoutRequest, LayoutResult, Open, Panel, Push, Rendered,
    SessionError, SessionHandle, SessionStatus, Shown,
};

#[cfg_attr(not(feature = "occt"), allow(unused_imports))]
pub use host::host_configure;
/// What a name in a layout means, for every other place that takes such names.
#[allow(unused_imports)] // `mcp/` again.
pub(crate) use layout::select;
pub use log::log_to_file;

/// How long a display build (or one exact query) may take before it is killed.
pub const DEFAULT_BUILD_TIMEOUT: Duration = Duration::from_secs(300);

/// What a session needs to start.
#[derive(Clone, Debug)]
pub struct SessionConfig {
    /// The `datum` binary whose hidden commands build and measure; normally this one.
    pub datum_exe: PathBuf,
    /// Where the viewer is served. Port 0: the system picks a free one, so two sessions never
    /// collide. Any address is allowed (to watch over a VPN); who can reach it is up to the user.
    pub bind: SocketAddr,
    pub build_timeout: Duration,
    /// How far the shown mesh may lie off the exact surface, mm; `None`: the build's default.
    pub deflection: Option<f64>,
}

impl SessionConfig {
    /// This binary, a free port on this machine, the default limits.
    pub fn new() -> std::io::Result<Self> {
        Ok(SessionConfig {
            datum_exe: std::env::current_exe()?,
            bind: SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
            build_timeout: DEFAULT_BUILD_TIMEOUT,
            deflection: None,
        })
    }
}

/// Start a session: bind the address, serve the page. No design is open yet. Needs a tokio
/// runtime, which must outlive the session; end it with [`SessionHandle::shutdown`].
pub async fn start(cfg: SessionConfig) -> std::io::Result<SessionHandle> {
    let listener = tokio::net::TcpListener::bind(cfg.bind).await?;
    let address = listener.local_addr()?;
    let (cmds, queue) = tokio::sync::mpsc::unbounded_channel();
    let session = session::Session::new(cfg, cmds.clone())?;
    let handle = SessionHandle::new(address, cmds);
    let http = http::HttpServer::start(listener, handle.clone());
    tokio::spawn(session.run(queue, http));
    tracing::info!(url = handle.url(), "serving");
    Ok(handle)
}
