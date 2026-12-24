//! Everything but geometry: builds, messages to the agent, layouts, exact queries, the
//! parameter panel.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::{
    Apart, ApartSpec, BBox, ChainStep, ChunkId, Curve, Face, Mountings, NodeRole, SourceRef,
    Surface,
};

// ---------------------------------------------------------------------------
// Viewer to server
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ClientMsg {
    /// The first frame of every connection. The server answers with its own
    /// [`ServerMsg::Hello`] and then the whole current state. `holds`: the chunks of scenes the
    /// viewer has from an earlier connection ([`crate::Assembler::holds`]); they are not sent.
    Hello {
        proto: u8,
        #[serde(default)]
        holds: Vec<ChunkId>,
    },
    /// Something of a scene that was sent is of no use. The viewer does not hold `chunks`, whatever
    /// the server believes. `again`: send the scene and the bodies of the running build once more.
    /// The viewer asks for that at most once in a build and for a chunk, or the two could go on for
    /// ever.
    Unusable { chunks: Vec<ChunkId>, again: bool },
    /// The Reload button: build the opened design again.
    Reload,
    /// The user pressed Send.
    Send(ViewerMessage),
    /// The builds this tab still refers to: the one it shows, and those of the picks in a
    /// message that is being written or on its way. The server keeps their geometry until the
    /// next list or the end of the connection.
    RefersTo { builds: Vec<u64> },
    /// An exact query; answered by [`ServerMsg::Answer`] with the same `request`.
    Query {
        request: u64,
        generation: u64,
        query: Query,
    },
    /// Nobody waits for the answer to this query any more: it does not come, and the work on it
    /// is stopped unless another page waits for the same.
    Cancel { request: u64 },
    /// Parameter panel: these pins replace all earlier ones; the server rebuilds. `live`: the
    /// user is still dragging, so this waits for the build that runs instead of ending it.
    ///
    /// `edited`: what the user has set or taken back since the last change, each with the
    /// [`ParamRow::since`] of the row it was done in. All the others the viewer only repeats from
    /// its rows, which can be older than those the server has: there it counts whether the server
    /// still holds them. Without it all are new.
    SetParams {
        pins: BTreeMap<String, String>,
        live: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        edited: Option<BTreeMap<String, u64>>,
    },
    /// Parameter panel: drop every pin and rebuild.
    ResetParams,
    /// Parameter panel: write the wrapper file for the current pins.
    SaveParams,
}

/// A message to the agent. It is SELF-CONTAINED: `picks` hold what the user saw when they
/// clicked, not ids the server would look up later, so a rebuild in between cannot change
/// what "this" means.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ViewerMessage {
    /// Made by the viewer, unique per message; the server drops a repeat.
    pub client_id: String,
    pub text: String,
    /// What was selected, first pick first. "Move this so it aligns with that" has two.
    pub picks: Vec<PickContext>,
    /// What the user measured and attached: "make this 10 mm".
    pub measurements: Vec<MeasureContext>,
    /// The values the user tried in the parameter panel and wants in the source ("Send to
    /// agent").
    pub parameters: Vec<ParamChange>,
    /// What the 3D view showed when they pressed Send. What it showed at each click is in the
    /// picks: between two clicks the user turns the model.
    pub view: ViewState,
}

impl ViewerMessage {
    /// The builds it is about: those the user clicked on, or the one they looked at when
    /// nothing is selected, and those they measured.
    pub fn builds(&self) -> impl Iterator<Item = u64> + '_ {
        let shown = self.picks.is_empty().then_some(self.view.generation);
        let clicked = self.picks.iter().map(|p| p.generation).chain(shown);
        clicked.chain(self.measurements.iter().map(|m| m.generation))
    }
}

/// One selected thing, captured at the moment of the click.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PickContext {
    /// The build the user clicked on; 0 for one of an earlier server.
    pub generation: u64,
    pub scope: PickScope,
    /// The breadcrumb, root first; the last entry is what is selected.
    pub path: Vec<PickedNode>,
    /// The face under the cursor (for [`PickScope::Face`] the selection itself).
    pub face: Option<Face>,
    /// Where the click hit, mm.
    pub point: Option<[f64; 3]>,
    /// The selected node and the number of `face`, in build `generation`. Only for finding them
    /// in that build again; everything there is to say about them is above.
    pub node: u32,
    pub face_index: Option<u32>,
    /// What the 3D view showed at the click, or when the thing was chosen in the tree. `None`
    /// when nobody looked: the kernel found it at a point.
    pub view: Option<ViewState>,
}

/// A measurement as the user saw it. Like a pick it holds everything there is to say, so a
/// rebuild cannot change what it was about.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeasureContext {
    /// The build it was taken on; 0 for one of an earlier server.
    pub generation: u64,
    pub kind: MeasureKind,
    /// The number the user saw, with its unit (`12.50 mm`).
    pub shown: String,
    /// The same number in full, mm or degrees.
    pub value: f64,
    /// The geometry gave both places, exactly. Else one is from the mesh, or the user chose it, or
    /// the direction, the grid or the cut it was found with, by eye.
    pub exact: bool,
    /// What it was taken from, in the order of the clicks.
    pub ends: Vec<MeasuredEnd>,
    /// The line as the view draws it, from point to point: of two bores the one between their axes.
    /// Empty where there is none.
    pub line: Vec<[f64; 3]>,
    /// The other numbers.
    pub numbers: Measurement,
    /// What the 3D view showed when it was attached to the message.
    pub view: Option<ViewState>,
}

impl MeasureContext {
    /// How far it is along X, Y and Z, where `value` is the distance between two places.
    pub fn delta(&self) -> Option<[f64; 3]> {
        let distance = matches!(self.kind, MeasureKind::Distance | MeasureKind::Things);
        match (&self.line[..], self.ends.len()) {
            ([a, b], 2) if distance => Some(std::array::from_fn(|k| b[k] - a[k])),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MeasureKind {
    /// From one point to another.
    Distance,
    /// Along several points, one after another.
    Path,
    /// Between the lines from the second point to the first and the third.
    Angle,
    /// Of whole faces, edges or parts: the smallest distance, or the size of one.
    Things,
}

/// One point, or one thing, a measurement was taken from.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeasuredEnd {
    /// `corner of plate`, `bore wall of bore_hole`, `free space`, `level with corner of plate, in
    /// free space`.
    pub name: String,
    /// What the point was caught by; `None` for a whole thing, and for a point that is only level
    /// with what was caught.
    pub snap: Option<SnapKind>,
    pub at: Option<[f64; 3]>,
    /// What it lies on.
    pub on: Option<PickContext>,
    /// For a point in free space: the plane it was chosen on.
    pub plane: Option<FreePlane>,
}

/// Where a measured point was found.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SnapKind {
    /// Where an edge begins or ends: a corner.
    End,
    /// Where two edges meet, or an edge goes through the cut plane.
    Intersection,
    Mid,
    /// The outermost points of a circle along an axis.
    Quad,
    Center,
    /// The foot of a perpendicular from the point before.
    Perpendicular,
    /// Where a line from the point before touches a circle.
    Tangent,
    /// Anywhere on an edge.
    Edge,
    /// Anywhere on a face.
    Face,
    /// Anywhere on a cut surface.
    Cut,
    /// A crossing of the grid on the construction plane.
    Grid,
    /// In free space, where the user pointed.
    Free,
}

/// The construction plane a point in free space was chosen on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FreePlane {
    /// `Top`, `Front`, …, or `a face`.
    pub name: String,
    pub origin: [f64; 3],
    pub normal: [f64; 3],
    /// How far the point is above it along the normal, mm.
    pub height: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PickScope {
    /// A part or a group.
    Part,
    /// A construction step (the default click).
    Feature,
    /// A single face (Alt+click).
    Face,
}

/// A breadcrumb entry: a [`crate::Node`] without its place in the scene's lists.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PickedNode {
    pub role: NodeRole,
    pub name: String,
    pub kind: String,
    pub source: Option<SourceRef>,
    pub chain: Vec<ChainStep>,
    pub copy: Option<u32>,
    pub bbox: Option<BBox>,
}

// ---------------------------------------------------------------------------
// The view
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Camera {
    pub eye: [f64; 3],
    pub target: [f64; 3],
    pub up: [f64; 3],
    /// The height of the picture at the target, mm.
    pub height: f64,
    pub perspective: bool,
}

/// The cut-view plane `normal · p = offset`; material on the positive side is hidden.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SectionPlane {
    pub normal: [f64; 3],
    pub offset: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ColorBy {
    /// A colour per part.
    #[default]
    Part,
    /// A colour per construction step.
    Feature,
    /// One neutral colour.
    Plain,
}

/// What the user's 3D view shows at one moment: enough to draw it again.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ViewState {
    /// The build it shows; 0 before there is one.
    pub generation: u64,
    pub camera: Option<Camera>,
    /// Width and height of the 3D view on the screen, in points (CSS pixels).
    pub size: [f64; 2],
    /// Names of the hidden parts.
    pub hidden: Vec<String>,
    /// The same as nodes of `generation`; what is below them is hidden too.
    pub hidden_nodes: Vec<u32>,
    pub section: Option<SectionPlane>,
    pub color_by: ColorBy,
    /// The parts were pulled apart, or it showed a step of the mounting.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub apart: Option<Box<Apart>>,
}

/// The view the AGENT set up, resolved against one generation. A viewer applies it when it
/// arrives; the user can change everything afterwards.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Layout {
    pub generation: u64,
    /// Which of the agent's requests this is, counted by the server. It sends one again for every
    /// build and every new tab, and that may then name other nodes; it is still the same view.
    pub request: u64,
    pub camera: Option<CameraSpec>,
    /// Node indices to hide, with everything below them.
    pub hidden: Vec<u32>,
    /// Node indices to mark.
    pub highlight: Vec<u32>,
    pub color_by: ColorBy,
    pub section: Option<SectionPlane>,
    /// Pull the parts apart, or show a step of the mounting.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub apart: Option<ApartSpec>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "view", rename_all = "snake_case")]
pub enum CameraSpec {
    /// A standard view, framed on `fit` (node indices; empty: everything visible).
    Named {
        name: NamedView,
        fit: Vec<u32>,
    },
    Exact {
        camera: Camera,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NamedView {
    /// Seen from front-right-above, as `datum draw` does.
    Iso,
    /// From -Y.
    Front,
    Back,
    Left,
    /// From +X.
    Right,
    Top,
    Bottom,
}

// ---------------------------------------------------------------------------
// Server to viewer
// ---------------------------------------------------------------------------

/// The scene itself is not here: it comes in binary frames ([`crate::codec`]).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ServerMsg {
    Hello {
        proto: u8,
        datum: String,
        title: String,
        /// Another one for every server. Each counts its builds from 1, so to a page that
        /// outlived one the numbers of its builds mean nothing any more.
        session: u64,
    },
    Build(BuildStatus),
    Layout(Layout),
    /// Every message of the session, oldest first (on connect).
    Messages {
        all: Vec<MessageRecord>,
    },
    /// One message, new or changed.
    Message(MessageRecord),
    Agent {
        link: AgentLink,
    },
    Answer {
        request: u64,
        result: Result<Answer, QueryError>,
    },
    /// The parameter panel; absent when the design was opened without one.
    Params {
        params: Option<Params>,
    },
    /// The wrapper was written.
    ParamsSaved {
        path: String,
    },
    /// Something the user asked for failed (a wrapper not written, a frame not understood).
    Failed {
        what: String,
        why: String,
    },
    /// The [`ViewerMessage`] with this `client_id` was not taken.
    Refused {
        client_id: String,
        why: String,
    },
}

/// The latest build and whether the shown scene is still the source's.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BuildStatus {
    /// The build this is about.
    pub generation: u64,
    pub state: BuildState,
    /// The generation of the scene on screen; `None` before the first good build.
    pub shown: Option<u64>,
    /// The last build that came to an end, well or not. While one runs this is an earlier one.
    pub finished: Option<u64>,
    /// The values the scene on screen was built with that the source does not have.
    pub tried: Vec<ParamChange>,
}

impl BuildStatus {
    /// The scene on screen is older than the last finished build, so that one failed. A build
    /// that runs does not change this: only its end can.
    pub fn stale(&self) -> bool {
        self.shown.is_some() && self.shown < self.finished
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum BuildState {
    /// Nothing was built yet.
    Idle,
    Running {
        trigger: Trigger,
    },
    Done {
        seconds: f64,
        triangles: u64,
        /// Faces whose origin is exact, and all faces: how far clicks can be trusted.
        faces_exact: u64,
        faces: u64,
        /// The design builds but emits nothing.
        empty: bool,
        warnings: Vec<Diagnostic>,
    },
    /// The source has errors.
    Rejected {
        diagnostics: Vec<Diagnostic>,
    },
    /// The build process died; `status` names the signal or exit code.
    Crashed {
        status: String,
        stderr_tail: String,
    },
    TimedOut {
        seconds: f64,
    },
    /// The opened file or folder is gone.
    SourceMissing {
        path: String,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Trigger {
    /// The agent called `show`.
    Agent,
    Reload,
    Params,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Diagnostic {
    /// `E0402`, `W0491`.
    pub code: Option<String>,
    pub error: bool,
    pub message: String,
    pub source: Option<SourceRef>,
    /// The diagnostic as `datum check` prints it, without colour codes.
    pub rendered: String,
}

/// A viewer message on its way to the agent and back.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MessageRecord {
    /// Given by the server, counting up; what the agent replies to.
    pub id: u64,
    pub message: ViewerMessage,
    pub state: MessageState,
    pub replies: Vec<String>,
    /// Set when the scene changed between the pick and Send: the generation then current.
    pub sent_at_generation: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MessageState {
    /// No agent has it yet.
    Queued,
    Delivered,
    Answered,
}

/// How messages reach the agent right now.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AgentLink {
    /// Pushed into the session.
    Push,
    /// The agent is waiting in `inbox`.
    Polling,
    /// Queued until the agent looks.
    NotListening,
    /// The session is over; the viewer is read-only.
    Ended,
    /// No agent belongs to this session (`datum configure`).
    Absent,
}

// ---------------------------------------------------------------------------
// Exact queries (answered by the kernel, never from the mesh)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "query", rename_all = "snake_case")]
pub enum Query {
    /// From `a` to `b`; with `b` absent, `a`'s own size. It is answered at once: a volume that takes
    /// long is left open ([`Measurement::volume_open`]).
    Measure { a: Target, b: Option<Target> },
    /// The size of a node ([`Answer::Measure`]) with its volume. It can take minutes.
    Volume { node: u32 },
    /// What is at (or nearest to) a point.
    Lookup { point: [f64; 3] },
    /// The outline a plane cuts.
    Section { plane: SectionPlane },
    /// The exact point that one found on the mesh stands for.
    Point(PointOn),
    /// How the assemblies of the scene are mounted. It can take minutes.
    Mounting,
}

/// Which point of an edge or a face is meant.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PointOn {
    /// A face or an edge.
    pub on: Target,
    pub rule: PointRule,
    /// About where, from the mesh: of several such points the nearest one is meant.
    pub near: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "rule", rename_all = "snake_case")]
pub enum PointRule {
    /// Just the nearest.
    Nearest,
    /// Half way along an edge.
    Middle,
    /// Where an edge goes through the plane, or on the line along which it cuts a face.
    OnPlane { plane: SectionPlane },
    /// The foot of a perpendicular from `from`.
    Foot { from: [f64; 3] },
    /// The foot of one on the line along which the plane cuts a face.
    FootOnPlane { from: [f64; 3], plane: SectionPlane },
    /// Where an edge meets this one.
    Crossing { edge: u32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "target", rename_all = "snake_case")]
pub enum Target {
    Face {
        face: u32,
    },
    Edge {
        edge: u32,
    },
    /// Everything below a node.
    Node {
        node: u32,
    },
    Point {
        at: [f64; 3],
    },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "answer", rename_all = "snake_case")]
pub enum Answer {
    Measure(Measurement),
    Lookup(Found),
    Section(SectionOutline),
    Point {
        at: [f64; 3],
    },
    /// An assembly without an order is in it too, with the reason ([`crate::NoOrder`]).
    Mounting(Mountings),
}

/// What is known exactly about a measurement; a field is absent where it has no meaning.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Measurement {
    /// Smallest distance, mm.
    pub distance: Option<f64>,
    /// Where it is taken.
    pub points: Option<[[f64; 3]; 2]>,
    /// `points[1] - points[0]`.
    pub delta: Option<[f64; 3]>,
    /// Between the two planes, axes or lines, 0 to 90 degrees.
    pub angle_deg: Option<f64>,
    /// Between two parallel axes, or an axis and a plane parallel to it, mm.
    pub axis_distance: Option<f64>,
    /// Between two parallel planes, mm.
    pub plane_distance: Option<f64>,
    /// Single targets, or the circle an edge / cylinder lies on.
    pub diameter: Option<f64>,
    pub length: Option<f64>,
    pub area: Option<f64>,
    /// What the solids of one body share counts once, as in a `volume` obligation; the parts of an
    /// assembly are added up.
    pub volume: Option<f64>,
    /// The two bounds of that volume, where it is known no closer.
    pub volume_between: Option<[f64; 2]>,
    /// Solids of the node may share something, and how much was not measured: [`Query::Volume`] does.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub volume_open: bool,
    pub bbox: Option<BBox>,
}

/// What a point lies on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Found {
    pub face: u32,
    /// From the asked point to the face, mm; 0 on it.
    pub distance: f64,
    pub pick: PickContext,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SectionOutline {
    pub curves: Vec<SectionCurve>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SectionCurve {
    /// The part that is cut.
    pub part: u32,
    pub curve: Curve,
    /// Along the curve: both ends of a line, samples otherwise.
    pub points: Vec<[f64; 3]>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "error", rename_all = "snake_case")]
pub enum QueryError {
    /// No build succeeded yet.
    NoScene,
    /// The ids are from another build.
    StaleRef { built: u64, current: u64 },
    /// The kernel could not measure it, or the query process died.
    Kernel { why: String },
    /// The source is not what the scene was built from any more: show it again.
    SourceChanged,
    /// It was stopped after so long.
    TimeLimit { seconds: f64 },
    /// The scene has no assembly of more than one part.
    OnePart,
}

impl std::fmt::Display for QueryError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            QueryError::NoScene => write!(f, "there is no finished build"),
            QueryError::StaleRef { built, current } => {
                write!(
                    f,
                    "this is about build {built}, the model is now build {current}"
                )
            }
            QueryError::Kernel { why } => write!(f, "{why}"),
            QueryError::SourceChanged => write!(f, "the source has changed, show it again"),
            QueryError::TimeLimit { seconds } => write!(f, "it took longer than {seconds:.0} s"),
            QueryError::OnePart => write!(f, "there is one part only, nothing is mounted"),
        }
    }
}

// ---------------------------------------------------------------------------
// The parameter panel
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Params {
    pub of: ParamsOf,
    pub rows: Vec<ParamRow>,
    /// So many [`ClientMsg::SetParams`] and [`ClientMsg::ResetParams`] of this connection are in
    /// these rows, so an answer to an earlier one is not taken for one to the last.
    pub heard: u64,
}

/// Whose parameters the panel shows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "of", rename_all = "snake_case")]
pub enum ParamsOf {
    /// The design as it was opened.
    Design,
    /// One part function, shown alone.
    Function {
        function: String,
        /// The wrapper file [`ClientMsg::SaveParams`] writes.
        output: String,
    },
}

/// A value the user tried instead of the source's. Like a pick it holds everything there is to
/// say, so a rebuild cannot change what it was about.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ParamChange {
    /// [`ParamRow::name`].
    pub name: String,
    /// The expression that sets it now, which is what the agent edits.
    pub source: Option<SourceRef>,
    /// What that comes to, with its unit; `None`: nothing sets it.
    pub from: Option<String>,
    /// The value tried, as typed (`4mm`).
    pub to: String,
    /// The formula the value replaces.
    pub formula: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ParamRow {
    /// Unique in the panel; the key of a pin.
    pub name: String,
    /// The heading it stands under and its name there; `None`: it stands by itself.
    pub group: Option<(String, String)>,
    /// The expression that sets it.
    pub source: Option<SourceRef>,
    /// The author's `///` text.
    pub doc: Option<String>,
    /// `Length`, `Angle`, `Count`.
    pub dimension: String,
    /// The unit the value is shown and typed in (`mm`); empty for a count.
    pub unit: String,
    /// The value in the current build, in `unit`.
    pub value: Option<f64>,
    /// What the source alone sets it to, in `unit`; `None`: nothing does, or it cannot be told.
    pub own: Option<f64>,
    /// The user's pin as typed (`62.5mm`); `None`: the default or formula decides.
    pub pin: Option<String>,
    /// The default is a formula over other parameters.
    pub formula: Option<String>,
    /// A slider's ends, in `unit`.
    pub range: Option<[f64; 2]>,
    /// Why the pin was refused.
    pub error: Option<String>,
    /// The build since which `name` means this number. After an edit of the source the same name
    /// can be that of another call; then nothing set in the row before is meant for this one.
    pub since: u64,
}

impl Surface {
    /// The surface in a few words for people (`cylinder Ø6.00`).
    pub fn short(&self) -> String {
        match self {
            Surface::Plane { .. } => "plane".into(),
            Surface::Cylinder { radius, .. } => format!("cylinder Ø{:.2}", 2.0 * radius),
            Surface::Cone { half_angle_deg, .. } => format!("cone {:.1}°", half_angle_deg.abs()),
            Surface::Sphere { radius, .. } => format!("sphere Ø{:.2}", 2.0 * radius),
            Surface::Torus { minor_radius, .. } => format!("torus r{minor_radius:.2}"),
            Surface::Other { name } => name.clone(),
        }
    }
}
