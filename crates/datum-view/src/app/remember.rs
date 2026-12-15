//! What is remembered for the user from one visit to the next: in the browser a cookie, natively
//! what eframe keeps.
//!
//! eframe would use the browser's storage, but that is kept apart for every port, and `datum mcp`
//! takes a free port each time. Cookies do not know ports.

/// How long a browser keeps it at most (Chrome's limit), seconds. Every visit starts it anew.
#[cfg(target_arch = "wasm32")]
const KEEP: u32 = 400 * 24 * 3600;

#[cfg(target_arch = "wasm32")]
pub fn get(_cc: &eframe::CreationContext<'_>, name: &str) -> Option<String> {
    let value = cookie(&page()?.cookie().ok()?, name)?.to_owned();
    write(name, &value);
    Some(value)
}

/// `value` is a plain word.
#[cfg(target_arch = "wasm32")]
pub fn set(_frame: &mut eframe::Frame, name: &str, value: &str) {
    write(name, value);
}

#[cfg(target_arch = "wasm32")]
fn write(name: &str, value: &str) {
    let text = format!("{name}={value}; max-age={KEEP}; path=/; samesite=lax");
    // A browser that takes no cookies forgets, and that is what its user wants.
    let _ = page().map(|p| p.set_cookie(&text));
}

#[cfg(target_arch = "wasm32")]
fn page() -> Option<web_sys::HtmlDocument> {
    use wasm_bindgen::JsCast as _;
    web_sys::window()?.document()?.dyn_into().ok()
}

#[cfg(not(target_arch = "wasm32"))]
pub fn get(cc: &eframe::CreationContext<'_>, name: &str) -> Option<String> {
    cc.storage?.get_string(name)
}

#[cfg(not(target_arch = "wasm32"))]
pub fn set(frame: &mut eframe::Frame, name: &str, value: &str) {
    if let Some(storage) = frame.storage_mut() {
        storage.set_string(name, value.to_owned());
    }
}

/// The value of one of a page's cookies, `a=1; b=2`. Other programs on this computer may have
/// left some too.
#[cfg(any(test, target_arch = "wasm32"))]
fn cookie<'a>(all: &'a str, name: &str) -> Option<&'a str> {
    all.split(';')
        .filter_map(|c| c.trim().split_once('='))
        .find(|(n, _)| *n == name)
        .map(|(_, value)| value)
}

#[cfg(test)]
mod tests {
    use super::cookie;

    #[test]
    fn a_cookie_is_found_among_others() {
        let all = "theme=dark; my-datum-scrolling=x;datum-scrolling=Mouse; flag; a=b=c";
        assert_eq!(cookie(all, "datum-scrolling"), Some("Mouse"));
        assert_eq!(cookie(all, "a"), Some("b=c"));
        assert_eq!(cookie(all, "flag"), None);
        assert_eq!(cookie("", "a"), None);
    }
}
