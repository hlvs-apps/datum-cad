//! The browser's entry: starts the app on the canvas of `index.html`.
//!
//! Whatever goes wrong ends as text on the page, over the canvas, and in the console. A
//! blank page would leave the user and the agent with nothing to report.

mod fullscreen;
mod touch;

use std::cell::RefCell;
use std::rc::Rc;

use egui::MouseWheelSource;
use egui_wgpu::wgpu;
use wasm_bindgen::prelude::{wasm_bindgen, Closure, JsValue};
use wasm_bindgen::JsCast as _;
use web_sys::{
    AddEventListenerOptions, Document, Event, HtmlCanvasElement, HtmlDocument, HtmlElement,
    HtmlTextAreaElement, PointerEvent, WheelEvent, Window,
};

use crate::app::ViewerApp;
use crate::buttons::Buttons;
use crate::scroll::{Reader, Wheel};
use fullscreen::FullScreen;
use touch::Fingers;

/// Where the browser keeps, for this tab alone, what a page that has to start anew leaves to the
/// next one.
const UNSENT: &str = "datum-unsent";

thread_local! {
    /// For [`device_lost`], which is called from anywhere.
    static RUNNER: RefCell<Option<eframe::WebRunner>> = const { RefCell::new(None) };
}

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
    RUNNER.set(Some(runner.clone()));

    wasm_bindgen_futures::spawn_local(async move {
        if let Err(reason) = run(&runner).await {
            log::error!("the viewer could not start: {reason}");
            show_notice(&start_failure(&reason));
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

    // WebGL tells the canvas that it lost the device, WebGPU tells the device's owner.
    let lost = Closure::<dyn FnMut()>::new(device_lost);
    canvas
        .add_event_listener_with_callback("webglcontextlost", lost.as_ref().unchecked_ref())
        .map_err(|e| format!("{e:?}"))?;
    // It listens as long as the page lives.
    lost.forget();

    let sources = Sources::default();
    watch_scrolling(&canvas, sources.clone()).map_err(|e| format!("{e:?}"))?;
    touch::make_room_for_the_keyboard(&window, &canvas).map_err(|e| format!("{e:?}"))?;

    runner
        .start(
            canvas,
            eframe::WebOptions::default(),
            Box::new(move |cc| {
                if let Some(gpu) = &cc.wgpu_render_state {
                    gpu.device.set_device_lost_callback(|reason, _| {
                        // Destroyed: by ourselves, when the page goes away.
                        if reason != wgpu::DeviceLostReason::Destroyed {
                            device_lost();
                        }
                    });
                }
                let buttons = Rc::default();
                watch_buttons(&window, &buttons, &cc.egui_ctx).map_err(|e| format!("{e:?}"))?;
                let screen = FullScreen::watch(&window, &cc.egui_ctx);
                let fingers = Fingers::watch(&window, &cc.egui_ctx);
                let mut app = ViewerApp::new(cc, server);
                if let Some(memory) = memory() {
                    if let Ok(Some(unsent)) = memory.get_item(UNSENT) {
                        app.take_up(&unsent);
                        let _ = memory.remove_item(UNSENT);
                    }
                }
                Ok(Box::new(Page {
                    app,
                    sources,
                    buttons,
                    screen: screen.map_err(|e| format!("{e:?}"))?,
                    fingers: fingers.map_err(|e| format!("{e:?}"))?,
                    frames: 0,
                }))
            }),
        )
        .await
        .map_err(|e| e.as_string().unwrap_or_else(|| format!("{e:?}")))
}

/// What sent the `wheel` events since the last frame, in their order.
type Sources = Rc<RefCell<Vec<MouseWheelSource>>>;

/// Notes what each `wheel` event comes from. eframe passes on only some of what they say and
/// hears them after us.
fn watch_scrolling(canvas: &HtmlCanvasElement, sources: Sources) -> Result<(), JsValue> {
    let options = AddEventListenerOptions::new();
    options.set_capture(true);
    options.set_passive(false);

    let mut reader = Reader::default();
    let wheel = Closure::<dyn FnMut(WheelEvent)>::new(move |event: WheelEvent| {
        // A pinch, or the key is held: either way a zoom, whatever it comes from.
        if event.ctrl_key() {
            return;
        }
        // Not in web-sys: no standard, or too new.
        let read = |name: &str| js_sys::Reflect::get(&event, &name.into()).ok();
        let number = |name| read(name).and_then(|v| v.as_f64()).unwrap_or(0.0);
        sources.borrow_mut().push(reader.source(&Wheel {
            time: event.time_stamp() / 1000.0,
            lines: event.delta_mode() != WheelEvent::DOM_DELTA_PIXEL,
            delta: [event.delta_x(), event.delta_y()],
            wheel_delta: [number("wheelDeltaX"), number("wheelDeltaY")],
            momentum: read("momentum").and_then(|v| v.as_bool()),
        }));
    });
    canvas.add_event_listener_with_callback_and_add_event_listener_options(
        "wheel",
        wheel.as_ref().unchecked_ref(),
        &options,
    )?;
    wheel.forget();

    // Safari zooms the page with a pinch unless every event of it is refused. eframe lets
    // those through that change nothing, the first one above all.
    let refuse = Closure::<dyn FnMut(Event)>::new(|event: Event| event.prevent_default());
    for name in ["gesturestart", "gesturechange", "gestureend"] {
        canvas.add_event_listener_with_callback_and_add_event_listener_options(
            name,
            refuse.as_ref().unchecked_ref(),
            &options,
        )?;
    }
    refuse.forget();
    Ok(())
}

/// Notes what is pressed, from every pointer event of the page and before eframe hears of it.
fn watch_buttons(
    window: &Window,
    buttons: &Rc<RefCell<Buttons>>,
    ctx: &egui::Context,
) -> Result<(), JsValue> {
    let options = AddEventListenerOptions::new();
    options.set_capture(true);
    options.set_passive(true);

    let (held, egui) = (buttons.clone(), ctx.clone());
    let pointer = Closure::<dyn FnMut(PointerEvent)>::new(move |event: PointerEvent| {
        let cancelled = event.type_() == "pointercancel";
        let down = event.buttons() != 0 && !cancelled;
        held.borrow_mut().heard(event.pointer_id(), down);
        if cancelled {
            // Nothing else asks for a frame then.
            egui.request_repaint();
        }
    });
    // It leaves the window with a `pointerout`, the last there is for now.
    for name in [
        "pointerdown",
        "pointermove",
        "pointerup",
        "pointerout",
        "pointercancel",
    ] {
        window.add_event_listener_with_callback_and_add_event_listener_options(
            name,
            pointer.as_ref().unchecked_ref(),
            &options,
        )?;
    }
    pointer.forget();

    // Safari says of no `wheel` event that a button is down. But where there is no pointer,
    // none is.
    let (held, egui) = (buttons.clone(), ctx.clone());
    let wheel = Closure::<dyn FnMut(WheelEvent)>::new(move |event: WheelEvent| {
        if event.buttons() == 0 && !egui.input(|i| i.pointer.has_pointer()) {
            let at = [event.client_x(), event.client_y()].map(|x| x as f32 / egui.zoom_factor());
            held.borrow_mut().back(at.into());
        }
    });
    window.add_event_listener_with_callback_and_add_event_listener_options(
        "wheel",
        wheel.as_ref().unchecked_ref(),
        &options,
    )?;
    wheel.forget();

    // Another window comes to the front, and may get the release.
    let (held, egui) = (buttons.clone(), ctx.clone());
    let blur = Closure::<dyn FnMut()>::new(move || {
        held.borrow_mut().lost();
        egui.request_repaint();
    });
    window.add_event_listener_with_callback("blur", blur.as_ref().unchecked_ref())?;
    blur.forget();
    Ok(())
}

/// The app, and the notice over it until there is something to see. The first frame is slow:
/// the browser compiles our shaders for it, and until then the canvas is an empty white page.
struct Page {
    app: ViewerApp,
    sources: Sources,
    buttons: Rc<RefCell<Buttons>>,
    screen: FullScreen,
    fingers: Fingers,
    /// Drawn so far, counted up to [`Page::SEEN`].
    frames: u8,
}

impl Page {
    /// When the browser asks for this frame, the first one is on the screen: it lets a page
    /// get ahead of the graphics device by one frame, not by two.
    const SEEN: u8 = 3;
}

impl eframe::App for Page {
    /// On the web eframe leaves open what a scroll event comes from, and passes on only the
    /// releases that the browser reports.
    fn raw_input_hook(&mut self, ctx: &egui::Context, input: &mut egui::RawInput) {
        self.buttons.borrow_mut().complete(ctx, &mut input.events);
        let fingers = self.fingers.used();
        self.app.use_fingers(ctx, fingers);
        let (esc, news) = self.screen.report(input, fingers);
        self.app.screen(ctx, esc, news);
        let mut noted = self.sources.borrow_mut();
        let mut noted = noted.drain(..);
        for event in &mut input.events {
            if let egui::Event::MouseWheel {
                source, modifiers, ..
            } = event
            {
                if !modifiers.ctrl {
                    *source = noted.next().unwrap_or(*source);
                }
            }
        }
        self.app.raw_input_hook(ctx, input);
    }

    fn logic(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        self.app.logic(ctx, frame);
    }

    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        self.app.ui(ui, frame);
        if self.frames < Self::SEEN {
            self.frames += 1;
            ui.ctx().request_repaint();
            if self.frames == Self::SEEN {
                hide_notice();
            }
        }
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    /// eframe does not do full screen for a page.
    ///
    /// Browsers offer the clipboard only to pages from this computer or over https. Opened
    /// from another one (over a VPN, say), the page has to go the old way.
    fn output_hook(&mut self, _ctx: &egui::Context, output: &mut egui::FullOutput) {
        self.screen.carry_out(output);
        if web_sys::window().is_some_and(|w| w.is_secure_context()) {
            return;
        }
        output.platform_output.commands.retain(|command| {
            let egui::OutputCommand::CopyText(text) = command else {
                return true;
            };
            if copy_by_selecting(text).is_none() {
                self.app.not_copied(text);
            }
            false
        });
    }
}

/// Select `text` in a field made for it and run the browser's own copy command.
fn copy_by_selecting(text: &str) -> Option<()> {
    let document = document()?;
    let field: HtmlTextAreaElement = document.create_element("textarea").ok()?.dyn_into().ok()?;
    field.set_value(text);
    // In sight for the browser, or it does not copy, but not for the user.
    let style = "position:fixed;top:0;left:0;width:1px;height:1px;opacity:0";
    field.set_attribute("style", style).ok()?;
    let body = document.body()?;
    // The keyboard goes to whatever has the focus, and must go there again afterwards.
    let focused = document.active_element();
    body.append_child(&field).ok()?;
    field.select();
    let page: Option<HtmlDocument> = document.dyn_into().ok();
    let copied = page.and_then(|d| d.exec_command("copy").ok());
    field.remove();
    if let Some(element) = focused.and_then(|e| e.dyn_into::<HtmlElement>().ok()) {
        let _ = element.focus();
    }
    (copied == Some(true)).then_some(())
}

/// The graphics device is gone: the driver was reset, or the computer woke up. Nothing would
/// ever be drawn again, so the page starts anew.
fn device_lost() {
    // Not now: it may be the app itself that is running and just heard of it.
    wasm_bindgen_futures::spawn_local(async { start_anew() });
}

/// The server still has the model and the conversation, and the browser keeps what was not sent.
/// Not twice in a row, or a broken driver would keep it starting forever.
fn start_anew() {
    const KEY: &str = "datum-restarted";
    const APART_MS: f64 = 30_000.0;
    let now = js_sys::Date::now();
    let memory = memory();
    let (unsent, written) = RUNNER.with_borrow(|runner| {
        let page = runner.as_ref().and_then(|r| r.app_mut::<Page>());
        page.map_or_else(Default::default, |mut page| {
            (page.app.unsent(), page.app.written().to_owned())
        })
    });
    let kept = match (&memory, unsent) {
        (_, None) => true,
        (Some(memory), Some(unsent)) => memory.set_item(UNSENT, &unsent).is_ok(),
        (None, Some(_)) => false,
    };
    let before = memory.as_ref().and_then(|m| m.get_item(KEY).ok().flatten());
    let just_did = before
        .and_then(|t| t.parse::<f64>().ok())
        .is_some_and(|t| now - t < APART_MS);
    let noted = memory.is_some_and(|m| m.set_item(KEY, &now.to_string()).is_ok());
    if noted && kept && !just_did {
        show_notice("The graphics device was reset. Starting the viewer again…");
        if let Some(window) = web_sys::window() {
            let _ = window.location().reload();
        }
        return;
    }
    let mut notice =
        "The browser lost the graphics device, so nothing can be drawn.\n\nReload the \
                      page to try again. If that does not help, restart the browser."
            .to_owned();
    if !kept {
        notice += "\n\nWhat was not sent yet will be gone then.";
        if !written.is_empty() {
            notice += &format!(" You were writing:\n\n{written}");
        }
    }
    show_notice(&notice);
}

/// What the browser keeps for this tab, also when the page is loaded again.
fn memory() -> Option<web_sys::Storage> {
    web_sys::window()?.session_storage().ok().flatten()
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
