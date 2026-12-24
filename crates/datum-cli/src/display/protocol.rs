//! How the viewer server and its child processes talk.
//!
//! ```text
//! datum __display-build <design> --out <dir> [--early] [--deflection <mm>]
//!                       [--wrapper <file>] [--fn <part>] [--set <name>=<value>]…
//!   first    <dir>/sources.json, as soon as the source is read: it is there however the
//!            build ends
//!   --early  as soon as a body is finished, its chunk in <dir>/<name of the chunk>.chunk and
//!            then a line on stdout: an Early as JSON. In any order. It promises nothing about
//!            how the build ends
//!   exit 0   <dir>/scene.bin, <dir>/summary.json, the shapes the query child reads, and what
//!            the mounting child reads
//!   exit 1   <dir>/diagnostics.json: the source was rejected. A part function that is gone or
//!            cannot be tuned any more is the source's fault too
//!   exit 2   a file cannot be read / written (stderr says which)
//!   else     it crashed (so does exit 1 without diagnostics.json)
//!
//! datum __display-query <dir>
//!   one Ask per stdin line, one Reply per stdout line, in order; ends with stdin. The viewer has
//!   two of them: one works on volumes, which can take minutes
//!
//! datum __display-mounting <dir>
//!   the same, for the one question how the scene is mounted
//!
//! datum __display-render <dir> --out <png> --legend <json>
//!   a RenderSpec as JSON on stdin; writes the picture and its Legend
//!   exit 0   both files are written
//!   exit 2   the spec or a file cannot be read / written (stderr says which)
//!   exit 3   the kernel could not draw it (stderr says why)
//! ```
//!
//! None of them writes anything else to stdout. All log to stderr.

use datum_view_proto::{
    Answer, CameraSpec, ChainStep, ChunkId, ColorBy, Diagnostic, Query, QueryError, Scene,
    SectionPlane, SourceRef,
};
use serde::{Deserialize, Serialize};

/// The scene as [`datum_view_proto::encode_scene`] wrote it, with generation 0.
pub const SCENE_FILE: &str = "scene.bin";
/// The file of a body that is finished before the scene.
pub fn chunk_file(chunk: ChunkId) -> String {
    format!("{chunk}.chunk")
}
/// What the build was made from, each file as it was when it was read ([`crate::serve::Sources`]):
/// the design with everything it imports, the project file and its name registry, STEP and STL
/// files, the printer calibration, and datum itself.
pub const SOURCES_FILE: &str = "sources.json";
/// A [`Summary`].
pub const SUMMARY_FILE: &str = "summary.json";
/// A list of [`Diagnostic`]s.
pub const DIAGNOSTICS_FILE: &str = "diagnostics.json";
/// A list of [`SavedBody`]s.
pub const BODIES_FILE: &str = "bodies.json";
/// A list of what is [`Missing`].
pub const MISSING_FILE: &str = "missing.json";

/// What was built and how, to compile it once more ([`super::mounting`]).
pub const DESIGN_FILE: &str = "design.json";
/// Which node of the scene every part, bolt, nut and spring of the assemblies is.
pub const MEMBERS_FILE: &str = "members.json";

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

/// One exact shape beside the scene.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SavedBody {
    /// Its file in the same folder.
    pub file: String,
    /// The scene node it is.
    pub node: u32,
    /// The first node of the body it is a piece of: what the pieces of one body share is there once.
    pub piece_of: u32,
    /// Its faces are the scene's `faces[0] .. faces[1]`, in the kernel's order.
    pub faces: [u32; 2],
    /// Likewise its edges.
    pub edges: [u32; 2],
}

/// Something the design has and the scene has not; the build's warnings say why. A group's
/// faces are then not the whole group.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Missing {
    /// The part at this node was built, but could not be meshed.
    Part(u32),
    /// The bolts, nuts and springs of the assembly at this node could not be placed.
    Hardware(u32),
}

impl Missing {
    /// What it is and why it is missing, for a sentence about an answer without it.
    pub fn said(self, scene: &Scene) -> String {
        let name = |node: u32| scene.nodes.get(node as usize).map_or("?", |n| &n.name);
        match self {
            Missing::Part(part) => {
                format!("`{}`, which was built but could not be meshed", name(part))
            }
            Missing::Hardware(group) => format!(
                "the bolts, nuts and springs of `{}`, which could not be placed",
                name(group)
            ),
        }
    }
}

/// A question to the query or the mounting child.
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
    /// What the whole design has and no answer knows of.
    pub missing: Vec<Missing>,
}

/// A picture to draw.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RenderSpec {
    /// Of the whole picture, pixels.
    pub width: u32,
    pub height: u32,
    /// One view each, side by side in a grid; empty: top, iso, front and right.
    #[serde(default)]
    pub cameras: Vec<CameraSpec>,
    #[serde(default)]
    pub color_by: ColorBy,
    /// Material on the positive side of the plane is cut away.
    #[serde(default)]
    pub section: Option<SectionPlane>,
    /// Scene nodes to leave out, with everything below them. A construction step cannot be
    /// taken out of the solid it shaped: only whole bodies disappear.
    #[serde(default)]
    pub hidden: Vec<u32>,
}

/// What the colours of a picture mean.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Legend {
    pub color_by: ColorBy,
    pub background: String,
    /// Where each view is in the picture, pixels from the top left.
    pub views: Vec<LegendView>,
    /// There are more things than colours: some entries have `same_color_as`.
    pub ambiguous: bool,
    /// Everything that can be seen, biggest first.
    pub entries: Vec<LegendEntry>,
    /// Parts that are hidden, behind others in every view, or [`Missing`].
    pub not_visible: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LegendView {
    /// `top`, `iso`, …, or `given` for an exact camera.
    pub name: String,
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LegendEntry {
    /// In plain words (`orange`).
    pub color: String,
    pub hex: String,
    pub name: String,
    /// The part it belongs to; itself for a part.
    pub part: Option<String>,
    /// Its scene node.
    pub node: u32,
    /// Names from the root down to it.
    pub path: Vec<String>,
    pub source: Option<SourceRef>,
    pub chain: Vec<ChainStep>,
    /// Pixels of exactly this colour that show it, over all views.
    pub pixels: u64,
    /// Other entries drawn in the same colour, each from its part down: tell them apart by
    /// place.
    pub same_color_as: Vec<String>,
}
