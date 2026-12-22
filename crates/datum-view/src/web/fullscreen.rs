//! Full screen in the browser.
//!
//! The app asks for it with [`ViewportCommand::Fullscreen`] and finds in its input whether it is
//! on, just as natively. eframe does neither of the two for a page.
//!
//! Esc is "one step back" in the app and "leave full screen" in the browser. The page asks for
//! the key in the two ways there are; held down it then still ends full screen, the browser sees
//! to that:
//!
//! - Safari from 26.4 and Firefox from 151 read `keyboardLock` when full screen is asked for.
//! - Chrome and Edge have `navigator.keyboard.lock`, but only for pages they call secure: over
//!   https, from this computer, or from an address the user trusts by a flag.
//!
//! Where neither works (Chrome over plain http) the browser keeps the key, and Esc ends full
//! screen and does nothing else. [`Esc`] tells the app, which then names its second key,
//! Backspace.
//!
//! Full screen that the browser or the system began (F11, the green button on a Mac) never ends
//! on Esc; in Safari only because the page refuses the key.

use std::cell::{Cell, RefCell};
use std::collections::BTreeSet;
use std::rc::Rc;

use egui::{ViewportCommand, ViewportId};
use js_sys::{Array, Function, Object, Promise, Reflect};
use wasm_bindgen::prelude::{Closure, JsValue};
use wasm_bindgen::JsCast as _;
use wasm_bindgen_futures::{spawn_local, JsFuture};
use web_sys::{AddEventListenerOptions, Document, HtmlCanvasElement, KeyboardEvent, Window};

use crate::app::{Esc, ScreenNews};

/// Full screen as seen by the page, shared with what listens to the browser.
#[derive(Clone)]
pub struct FullScreen {
    window: Window,
    document: Document,
    egui: egui::Context,
    /// Esc comes to the page also in full screen.
    esc_is_ours: Rc<Cell<bool>>,
    news: Rc<RefCell<Vec<ScreenNews>>>,
}

impl FullScreen {
    pub fn watch(window: &Window, egui: &egui::Context) -> Result<Self, JsValue> {
        let this = FullScreen {
            window: window.clone(),
            document: window.document().ok_or("the page has no document")?,
            egui: egui.clone(),
            esc_is_ours: Rc::default(),
            news: Rc::default(),
        };

        let here = this.clone();
        let changed = Closure::<dyn FnMut()>::new(move || {
            if !here.on() {
                // For the other things the browser does on Esc.
                here.call_keyboard("unlock", &Array::new());
            }
            here.egui.request_repaint();
        });
        this.document.add_event_listener_with_callback(
            "fullscreenchange",
            changed.as_ref().unchecked_ref(),
        )?;
        changed.forget();

        this.watch_keys()?;
        Ok(this)
    }

    /// Who holds Esc wants to leave full screen, not to go back step by step, and who holds a
    /// letter wants what it does once. egui and Chrome do not always tell a key that is held.
    fn watch_keys(&self) -> Result<(), JsValue> {
        let options = AddEventListenerOptions::new();
        options.set_capture(true);
        let held = Rc::new(RefCell::new(BTreeSet::new()));
        // Whatever comes to the front instead of the page gets the release.
        let keys = held.clone();
        let gone = Closure::<dyn FnMut()>::new(move || keys.borrow_mut().clear());
        let call = gone.as_ref().unchecked_ref();
        self.window.add_event_listener_with_callback("blur", call)?;
        self.document
            .add_event_listener_with_callback("visibilitychange", call)?;
        gone.forget();
        let here = self.clone();
        let key = Closure::<dyn FnMut(KeyboardEvent)>::new(move |event: KeyboardEvent| {
            let mut held = held.borrow_mut();
            // A Mac does not tell the release of what was pressed with Cmd.
            if event.type_() == "keyup" || event.meta_key() {
                held.remove(&event.code());
                return;
            }
            let again = !held.insert(event.code()) || event.repeat();
            // Text is written into another element.
            let canvas = event
                .target()
                .is_some_and(|t| t.has_type::<HtmlCanvasElement>());
            let mut unheard = again && canvas && !event.key().starts_with("Arrow");
            if event.key() == "Escape" && !event.is_composing() {
                match here.esc() {
                    // Or Safari ends the full screen of its window.
                    Esc::Back => event.prevent_default(),
                    Esc::EndsFullScreen => unheard = true,
                }
            }
            if unheard {
                // eframe listens after us.
                event.stop_immediate_propagation();
            }
        });
        for name in ["keydown", "keyup"] {
            self.window
                .add_event_listener_with_callback_and_add_event_listener_options(
                    name,
                    key.as_ref().unchecked_ref(),
                    &options,
                )?;
        }
        key.forget();
        Ok(())
    }

    /// The page itself is in full screen, not just the browser's window.
    fn on(&self) -> bool {
        self.document.fullscreen_element().is_some()
    }

    fn esc(&self) -> Esc {
        match self.on() && !self.esc_is_ours.get() {
            true => Esc::EndsFullScreen,
            false => Esc::Back,
        }
    }

    /// Tell egui and the app how things stand. `fingers`: on a phone every page is as large as
    /// its window, and one started from the home screen nearly as large as the screen.
    pub fn report(&self, input: &mut egui::RawInput, fingers: bool) -> (Esc, Vec<ScreenNews>) {
        let viewport = input.viewports.entry(ViewportId::ROOT).or_default();
        viewport.fullscreen = Some(self.on() || !fingers && self.covers_the_screen());
        (self.esc(), self.news.take())
    }

    /// Do what the app asked for.
    pub fn carry_out(&self, output: &mut egui::FullOutput) {
        for viewport in output.viewport_output.values_mut() {
            viewport.commands.retain(|command| {
                match command {
                    ViewportCommand::Fullscreen(true) => self.enter(),
                    ViewportCommand::Fullscreen(false) => self.leave(),
                    _ => return true,
                }
                false
            });
        }
    }

    fn enter(&self) {
        if self.on() {
            return;
        }
        let Ok(wanted) = self.request() else {
            self.tell(ScreenNews::Refused);
            return;
        };
        let locked = self.call_keyboard("lock", &Array::of1(&Array::of1(&"Escape".into())));
        if locked.is_some() {
            self.esc_is_ours.set(true);
        }
        let here = self.clone();
        spawn_local(async move {
            if JsFuture::from(wanted).await.is_err() {
                here.tell(ScreenNews::Refused);
            }
            if let Some(locked) = locked {
                if JsFuture::from(locked).await.is_err() {
                    here.esc_is_ours.set(false);
                    here.egui.request_repaint();
                }
            }
        });
    }

    /// Not with web-sys: it does not know `keyboardLock`.
    fn request(&self) -> Result<Promise, JsValue> {
        let page = self.document.document_element().ok_or("an empty page")?;
        let request: Function = Reflect::get(&page, &"requestFullscreen".into())?.dyn_into()?;
        let options = Object::new();
        Reflect::set(&options, &"navigationUI".into(), &"hide".into())?;
        // A browser reads only the options it knows, so being read is the answer.
        self.esc_is_ours.set(false);
        let ours = self.esc_is_ours.clone();
        let read = Closure::<dyn FnMut() -> JsValue>::new(move || {
            ours.set(true);
            "browser".into()
        });
        let property = Object::new();
        Reflect::set(&property, &"get".into(), read.as_ref())?;
        Reflect::define_property(&options, &"keyboardLock".into(), &property)?;
        request.call1(&page, &options)?.dyn_into()
    }

    /// `navigator.keyboard`, which Chrome and Edge have on pages they call secure.
    fn call_keyboard(&self, what: &str, arguments: &Array) -> Option<Promise> {
        let get = |of: &JsValue, name: &str| Reflect::get(of, &name.into()).ok();
        let keyboard = get(&get(&self.window, "navigator")?, "keyboard")?;
        let call: Function = get(&keyboard, what)?.dyn_into().ok()?;
        call.apply(&keyboard, arguments).ok()?.dyn_into().ok()
    }

    fn leave(&self) {
        match self.on() {
            true => self.document.exit_fullscreen(),
            false => self.tell(ScreenNews::NotOurs),
        }
    }

    fn tell(&self, news: ScreenNews) {
        self.news.borrow_mut().push(news);
        self.egui.request_repaint();
    }

    /// Whether the page is all there is to see. Then full screen began outside of the page, which
    /// is told nothing about it.
    fn covers_the_screen(&self) -> bool {
        // The strip next to the camera of a MacBook is never the page's.
        const CAMERA: f64 = 40.0;
        // Less than any title. Sizes are rounded, and a zoomed page's twice.
        const NO_TITLE: f64 = 4.0;
        let number = |v: Result<JsValue, JsValue>| v.ok().and_then(|v| v.as_f64());
        let w = &self.window;
        let measured = || {
            let (inner, outer) = (number(w.inner_width())?, number(w.outer_width())?);
            let (page, window) = (number(w.inner_height())?, number(w.outer_height())?);
            let screen = f64::from(w.screen().ok()?.height().ok()?);
            // A zoomed page counts in points of its own.
            let page = page * outer / inner.max(1.0);
            Some(screen - page <= CAMERA && window - page <= NO_TITLE)
        };
        measured().unwrap_or(false)
    }
}
