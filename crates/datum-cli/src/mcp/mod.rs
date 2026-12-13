//! `datum mcp`: the viewer's tools for an AI agent, as an MCP server on stdio. The agent's
//! client starts it; it ends when the client closes stdin.
//!
//! ```text
//!  Claude Code, Codex, … ──stdio──► server.rs (protocol) ─► tools.rs ─► serve::SessionHandle
//!            ▲                                                              │
//!            └──────────── push.rs: the user's messages, pushed ◄───────────┘
//! ```
//!
//! stdout belongs to the protocol alone: one stray line breaks the connection.
//! [`take_stdio`] moves the protocol to descriptors of its own before anything else runs, so a
//! print anywhere in this process, the geometry kernel's included, ends up on stderr.

mod args;
mod names;
mod push;
#[cfg(test)]
mod sample;
mod server;
mod text;
mod tools;

use std::process::ExitCode;
use std::sync::Arc;

use rmcp::service::ServerInitializeError;
use rmcp::ServiceExt;
use tokio::io::{AsyncRead, AsyncWrite};

use server::Server;
pub use tools::Setup;
use tools::Tools;

use crate::serve;

type Input = Box<dyn AsyncRead + Send + Unpin>;
type Output = Box<dyn AsyncWrite + Send + Unpin>;

pub fn run(setup: Setup) -> ExitCode {
    let fail = |why: String| {
        eprintln!("error: {why}");
        ExitCode::from(2)
    };
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
    {
        Ok(r) => r,
        Err(e) => return fail(format!("cannot start the server: {e}")),
    };
    let done = runtime.block_on(async {
        let (input, output) = match take_stdio() {
            Ok(pair) => pair,
            Err(e) => return fail(format!("cannot take over stdin and stdout: {e}")),
        };
        match serve::log_to_file("mcp") {
            Ok(path) => eprintln!("datum mcp: the log is {}", path.display()),
            Err(e) => eprintln!("datum mcp: no log file: {e}"),
        }
        let tools = Arc::new(Tools::new(setup));
        let server = Server {
            tools: tools.clone(),
        };
        let service = tokio::select! {
            started = server.serve((input, output)) => match started {
                Ok(service) => service,
                // The client looked and left.
                Err(ServerInitializeError::ConnectionClosed(_)) => return ExitCode::SUCCESS,
                Err(e) => return fail(format!("the client's handshake failed: {e}")),
            },
            _ = asked_to_stop() => return ExitCode::SUCCESS,
        };
        tokio::select! {
            _ = service.waiting() => {}
            _ = asked_to_stop() => {}
        }
        tools.shutdown().await;
        ExitCode::SUCCESS
    });
    // A read of stdin may still hang in a thread; nobody waits for it.
    runtime.shutdown_background();
    done
}

async fn asked_to_stop() {
    #[cfg(unix)]
    {
        use tokio::signal::unix::{signal, SignalKind};
        if let Ok(mut term) = signal(SignalKind::terminate()) {
            tokio::select! {
                _ = term.recv() => {}
                _ = tokio::signal::ctrl_c() => {}
            }
            return;
        }
    }
    let _ = tokio::signal::ctrl_c().await;
}

/// The client's pipes, out of reach for everything else: descriptor 1 becomes stderr and
/// descriptor 0 the null device, so neither a print nor a child process can touch the protocol.
#[cfg(unix)]
fn take_stdio() -> std::io::Result<(Input, Output)> {
    use std::fs::File;
    use std::os::fd::{AsFd, AsRawFd};

    let input = std::io::stdin().as_fd().try_clone_to_owned()?;
    let output = std::io::stdout().as_fd().try_clone_to_owned()?;
    let null = File::open("/dev/null")?;
    for (from, to) in [(null.as_raw_fd(), 0), (2, 1)] {
        // SAFETY: both descriptors are open, and dup2 touches no memory.
        if unsafe { libc::dup2(from, to) } < 0 {
            return Err(std::io::Error::last_os_error());
        }
    }
    Ok((
        Box::new(tokio::fs::File::from_std(File::from(input))),
        Box::new(tokio::fs::File::from_std(File::from(output))),
    ))
}

/// Without descriptors to move, the rule stands on its own: nothing here prints to stdout.
#[cfg(not(unix))]
fn take_stdio() -> std::io::Result<(Input, Output)> {
    let (input, output) = rmcp::transport::stdio();
    Ok((Box::new(input), Box::new(output)))
}
