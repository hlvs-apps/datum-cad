// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPCAFControl_ExternFile`: another file in which the shape of a product is.
//!
//! This crate opens no such file by itself: it reads only what the caller gives it, and that may be other files
//! ([`Files`]). Without them the product stays without a shape and knows the name of the file, and whoever needs the shape
//! says that it is missing.

use crate::step_control::{ReturnStatus, WorkSession};

/// Other files, by their path, for the products whose shape is in one. A file may name any path: what may be read is
/// decided here.
pub trait Files {
    fn exists(&self, path: &str) -> bool;
    fn read(&self, path: &str) -> std::io::Result<Vec<u8>>;
}

/// `OSD_Path::AbsolutePath`: the path of a file that the file `main` calls `name`. `../` takes a folder off that of `main`,
/// and both kinds of slashes count.
pub fn path_beside(main: &str, name: &str) -> String {
    if name.starts_with('/') || name.as_bytes().get(1) == Some(&b':') {
        return name.into();
    }
    let mut folder = main.rfind('/').map(|i| &main[..i]);
    let slashes = name.replace('\\', "/");
    let mut parts = slashes.split('/').filter(|p| !p.is_empty()).peekable();
    while parts.next_if_eq(&"..").is_some() {
        occt_parallel::tick();
        folder = match folder {
            Some(f) if !f.is_empty() => Some(f.rfind('/').map_or("", |i| &f[..i])),
            // There is no folder above.
            _ => return name.into(),
        };
    }
    let rest = parts.collect::<Vec<_>>().join("/");
    folder.map_or(rest.clone(), |f| format!("{f}/{rest}"))
}

#[derive(Default)]
pub struct ExternFile {
    /// What is in the file, or goes into it when it is written.
    pub ws: WorkSession,
    pub name: String,
    /// The product whose shape is in the file: the first one of the file, if it was read.
    pub product: Option<usize>,
    /// Nothing says that it is a STEP file, and there is none with this name: a drawing, a list.
    pub is_document: bool,
    /// Why it was not read.
    pub why: Option<String>,
    pub load_status: ReturnStatus,
    pub transfer_status: bool,
    pub write_status: ReturnStatus,
}
