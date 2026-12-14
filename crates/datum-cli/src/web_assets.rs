//! The viewer's web page, embedded in this binary. `build_viewer.rs` compiles it.

// `FILES`: (path, MIME type, bytes) of every file; `HASH`: over all of them.
include!(concat!(env!("OUT_DIR"), "/viewer_assets.rs"));

/// The file `path` (no leading slash; `""` is the page itself) as (MIME type, bytes).
pub fn asset(path: &str) -> Option<(&'static str, &'static [u8])> {
    let path = if path.is_empty() { "index.html" } else { path };
    FILES
        .iter()
        .find(|(name, _, _)| *name == path)
        .map(|&(_, mime, bytes)| (mime, bytes))
}

/// Changes whenever any file of the page does: the value for an `ETag` header (which wants
/// it in double quotes). One for all files, because they only work together: a browser that
/// kept an old one must fetch them all again after a datum update.
pub fn asset_etag() -> &'static str {
    HASH
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The page, the script and the module name each other, and the names are made in three
    /// places (index.html, the crate's name, wasm-bindgen).
    #[test]
    fn every_file_the_page_loads_is_embedded() {
        let text = |path: &str| String::from_utf8_lossy(asset(path).expect(path).1).into_owned();
        assert!(text("").contains("\"./datum_view.js\""));
        assert!(text("datum_view.js").contains("datum_view_bg.wasm"));
        let (mime, bytes) = asset("datum_view_bg.wasm").expect("the module");
        assert_eq!(mime, "application/wasm");
        assert!(bytes.starts_with(b"\0asm"));
        assert!(text("").contains("\"manifest.webmanifest\""));
        assert!(text("manifest.webmanifest").contains("\"icon.png\""));
        assert!(asset("icon.png").is_some());
    }
}
