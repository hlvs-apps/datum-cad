//! What a page on a phone has to see to itself: whether it is used with fingers, and the keyboard
//! that comes up over it.

use wasm_bindgen::prelude::{Closure, JsValue};
use wasm_bindgen::JsCast as _;
use web_sys::{HtmlCanvasElement, MediaQueryList, VisualViewport, Window};

/// The browser's answer to what the user mostly points with. A laptop with a touch screen has a
/// touchpad, and so has a tablet once its keyboard is attached.
pub struct Fingers(Option<MediaQueryList>);

impl Fingers {
    pub fn watch(window: &Window, egui: &egui::Context) -> Result<Self, JsValue> {
        let query = window.match_media("(pointer: coarse)")?;
        if let Some(query) = &query {
            let egui = egui.clone();
            let changed = Closure::<dyn FnMut()>::new(move || egui.request_repaint());
            query.add_event_listener_with_callback("change", changed.as_ref().unchecked_ref())?;
            changed.forget();
        }
        Ok(Fingers(query))
    }

    pub fn used(&self) -> bool {
        self.0.as_ref().is_some_and(MediaQueryList::matches)
    }
}

/// The page is so much higher than what one sees of it: less is a rounding or a bar that slides.
const KEYBOARD: f64 = 80.0;

/// Safari lays the keyboard over the page and moves the page up under it, so that the line one
/// writes in is in sight and the model is not. Let the canvas be what is left of the window
/// instead; eframe follows its size.
pub fn make_room_for_the_keyboard(
    window: &Window,
    canvas: &HtmlCanvasElement,
) -> Result<(), JsValue> {
    let Some(seen) = window.visual_viewport() else {
        return Ok(());
    };
    let (window, canvas, view) = (window.clone(), canvas.clone(), seen.clone());
    let fit = Closure::<dyn FnMut()>::new(move || {
        // It keeps the size it had, which is none too large.
        let _ = fit(&window, &canvas, &view);
    });
    for name in ["resize", "scroll"] {
        seen.add_event_listener_with_callback(name, fit.as_ref().unchecked_ref())?;
    }
    fit.forget();
    Ok(())
}

fn fit(window: &Window, canvas: &HtmlCanvasElement, seen: &VisualViewport) -> Result<(), JsValue> {
    let style = canvas.style();
    let page = window.inner_height()?.as_f64().unwrap_or(0.0);
    // Who enlarges the page sees less of it as well.
    let enlarged = (seen.scale() - 1.0).abs() > 0.01;
    if enlarged || page - seen.height() < KEYBOARD {
        style.remove_property("height")?;
        style.remove_property("transform")?;
        return Ok(());
    }
    style.set_property("height", &format!("{}px", seen.height()))?;
    style.set_property("transform", &format!("translateY({}px)", seen.offset_top()))
}
