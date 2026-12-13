//! The browser's entry: starts the app on the canvas of `index.html`.
//!
//! Whatever goes wrong ends as text on the page, over the canvas, and in the console. A
//! blank page would leave the user and the agent with nothing to report.

use wasm_bindgen::prelude::wasm_bindgen;
use wasm_bindgen::JsCast as _;
use web_sys::{Document, HtmlCanvasElement, HtmlElement};

use crate::app::ViewerApp;

/// Runs when the page has loaded the module.
#[wasm_bindgen(start)]
fn start() {
    // The log level of the libraries below us: wgpu and egui explain a failure there.
    let _ = eframe::WebLogger::init(log::LevelFilter::Warn);

    // `WebRunner::new` installs the hook that writes to the console and then calls this one.
    std::panic::set_hook(Box::new(|panic| {
        show_notice(&format!(
            "The viewer crashed and has stopped. This is a bug in datum.\n\n{panic}\n\n\
             The browser's console has the call stack. Reload the page to start again."
        ));
    }));
    let runner = eframe::WebRunner::new();

    wasm_bindgen_futures::spawn_local(async move {
        match run(&runner).await {
            Ok(()) => hide_notice(),
            Err(reason) => {
                log::error!("the viewer could not start: {reason}");
                show_notice(&start_failure(&reason));
            }
        }
    });
}

async fn run(runner: &eframe::WebRunner) -> Result<(), String> {
    let window = web_sys::window().ok_or("there is no window")?;
    let document = window.document().ok_or("the page has no document")?;
    let canvas = document
        .get_element_by_id("viewer")
        .and_then(|element| element.dyn_into::<HtmlCanvasElement>().ok())
        .ok_or("the page has no canvas with the id \"viewer\"")?;

    // The server that served this page is the one to talk to, at whatever name and port
    // the browser reached it.
    let location = window.location();
    let host = location.host().map_err(|e| format!("{e:?}"))?;
    let scheme = match location.protocol().map_err(|e| format!("{e:?}"))?.as_str() {
        "https:" => "wss",
        _ => "ws",
    };
    let server = format!("{scheme}://{host}/ws");

    runner
        .start(
            canvas,
            eframe::WebOptions::default(),
            Box::new(|cc| Ok(Box::new(ViewerApp::new(cc, server)))),
        )
        .await
        .map_err(|e| e.as_string().unwrap_or_else(|| format!("{e:?}")))
}

/// What the page says when the app did not start.
fn start_failure(reason: &str) -> String {
    if has_webgl2() {
        return format!("The viewer could not start.\n\n{reason}");
    }
    // WebGPU is tried first, so a start that failed without WebGL2 had neither.
    format!(
        "This browser offers neither WebGPU nor WebGL2, and the viewer needs one of them to \
         draw.\n\nTurn on hardware acceleration in the browser's settings, or open this page \
         in a current Firefox, Chrome, Edge or Safari.\n\nThe browser said: {reason}"
    )
}

/// Asks a canvas of its own: the page's canvas may already be bound to WebGPU.
fn has_webgl2() -> bool {
    document()
        .and_then(|d| d.create_element("canvas").ok())
        .and_then(|e| e.dyn_into::<HtmlCanvasElement>().ok())
        .and_then(|c| c.get_context("webgl2").ok())
        .flatten()
        .is_some()
}

fn document() -> Option<Document> {
    web_sys::window()?.document()
}

fn element(id: &str) -> Option<HtmlElement> {
    document()?.get_element_by_id(id)?.dyn_into().ok()
}

fn show_notice(text: &str) {
    if let Some(body) = element("notice-text") {
        body.set_text_content(Some(text));
    }
    if let Some(notice) = element("notice") {
        notice.set_hidden(false);
    }
}

fn hide_notice() {
    if let Some(notice) = element("notice") {
        notice.set_hidden(true);
    }
}
