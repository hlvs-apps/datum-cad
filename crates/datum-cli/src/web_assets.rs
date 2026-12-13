//! The viewer's web page, embedded in this binary.

/// The file `path` (no leading slash; `""` is the page itself) as (MIME type, bytes).
// Served by `serve/` as it lands on this branch.
#[allow(dead_code)]
pub fn asset(path: &str) -> Option<(&'static str, &'static [u8])> {
    match path {
        "" | "index.html" => Some((
            "text/html; charset=utf-8",
            b"<!doctype html><title>datum viewer</title><p>The viewer is not built yet.",
        )),
        _ => None,
    }
}
