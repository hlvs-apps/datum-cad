//! How the viewer server and its child processes talk.
//!
//! ```text
//! datum __display-build <design> --out <dir> [--deflection <mm>] [--fn <part>] [--set <name>=<value>]…
//!   exit 0   <dir>/scene.bin, <dir>/summary.json and the shapes the query child reads
//!   exit 1   <dir>/diagnostics.json: the source was rejected
//!   exit 2   the invocation is wrong or a file cannot be read / written (stderr says which)
//!   else     it crashed (so does exit 1 without diagnostics.json)
//!
//! datum __display-query <dir>
//!   one Ask per stdin line, one Reply per stdout line, in order; ends with stdin
//! ```
//!
//! Neither child writes anything else to stdout. Both log to stderr.
// Used by `serve/` and the two hidden commands as they land on this branch.
#![allow(dead_code)]

use datum_view_proto::{Answer, Diagnostic, Query, QueryError};
use serde::{Deserialize, Serialize};

/// The scene as [`datum_view_proto::encode_scene`] wrote it, with generation 0.
pub const SCENE_FILE: &str = "scene.bin";
/// A [`Summary`].
pub const SUMMARY_FILE: &str = "summary.json";
/// A list of [`Diagnostic`]s.
pub const DIAGNOSTICS_FILE: &str = "diagnostics.json";

/// What a good build reports besides its scene.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Summary {
    pub triangles: u64,
    pub faces: u64,
    /// Faces whose origin the kernel's history names exactly.
    pub faces_exact: u64,
    /// The design compiles but emits nothing.
    pub empty: bool,
    pub warnings: Vec<Diagnostic>,
}

/// A question to the query child.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Ask {
    pub request: u64,
    pub query: Query,
}

/// Its answer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Reply {
    pub request: u64,
    pub result: Result<Answer, QueryError>,
}
