//! `datum configure`: a session of its own for the parameter panel, until Ctrl+C.

use std::net::SocketAddr;
use std::path::Path;
use std::process::{ExitCode, Stdio};

use super::{log_to_file, start, Open, Panel, SessionConfig};

/// Serve `design` with a parameter panel, print the address and open it in the browser.
/// Returns after Ctrl+C (or a closed terminal), with everything cleaned up.
pub fn host_configure(design: &Path, panel: Panel, bind: SocketAddr) -> ExitCode {
    if let Err(e) = log_to_file("configure") {
        eprintln!("warning: no log is written: {e}");
    }
    let runtime = match tokio::runtime::Runtime::new() {
        Ok(runtime) => runtime,
        Err(e) => {
            eprintln!("error: cannot start the viewer: {e}");
            return ExitCode::from(2);
        }
    };
    match runtime.block_on(host(design, panel, bind)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(why) => {
            eprintln!("error: {why}");
            ExitCode::from(2)
        }
    }
}

async fn host(design: &Path, panel: Panel, bind: SocketAddr) -> Result<(), String> {
    // Before anything can need cleaning up.
    let mut end = std::pin::pin!(asked_to_end()?);
    let cfg = SessionConfig {
        bind,
        agent: false,
        ..SessionConfig::new().map_err(|e| format!("cannot find this program's own file: {e}"))?
    };
    let session = start(cfg)
        .await
        .map_err(|e| format!("the viewer cannot start: {e}"))?;
    let open = Open {
        design: design.to_path_buf(),
        panel: Some(panel),
    };
    match session.open(open).await {
        Ok(None) => {}
        Ok(Some(lost)) => eprintln!("note: {lost}"),
        Err(e) => {
            session.shutdown().await;
            return Err(e.to_string());
        }
    }
    // The tabs show how it ends; a tab that comes late gets the result.
    let _ = session.reload().await;
    let url = session.url();
    println!("The viewer is at {url}\nCtrl+C ends it.");
    tokio::select! {
        () = open_browser(&url) => end.await,
        () = &mut end => {}
    }
    session.shutdown().await;
    Ok(())
}

/// Best effort: the address is on the terminal.
async fn open_browser(url: &str) {
    let program = if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    let mut command = tokio::process::Command::new(program);
    command
        .arg(url)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    // Its own group: a browser it starts must survive our Ctrl+C.
    #[cfg(unix)]
    command.process_group(0);
    let why = match command.status().await {
        Ok(status) if status.success() => return,
        Ok(status) => status.to_string(),
        Err(e) => e.to_string(),
    };
    eprintln!("note: no browser was opened (`{program}`: {why}); open the address yourself");
}

/// Ctrl+C, a closed terminal or a plain `kill`. Listens from the call on, not from the first
/// poll; without it each of them would end the process before it has cleaned up.
#[cfg(unix)]
pub fn asked_to_end() -> Result<impl std::future::Future<Output = ()>, String> {
    use tokio::signal::unix::{signal, SignalKind};
    let listen = |kind| signal(kind).map_err(|e| format!("cannot listen for signals: {e}"));
    let mut interrupt = listen(SignalKind::interrupt())?;
    let mut hangup = listen(SignalKind::hangup())?;
    let mut terminate = listen(SignalKind::terminate())?;
    Ok(async move {
        tokio::select! {
            _ = interrupt.recv() => {}
            _ = hangup.recv() => {}
            _ = terminate.recv() => {}
        }
    })
}

#[cfg(not(unix))]
pub fn asked_to_end() -> Result<impl std::future::Future<Output = ()>, String> {
    Ok(async {
        let _ = tokio::signal::ctrl_c().await;
    })
}
