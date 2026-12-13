//! The 3D view as an egui widget.

use std::collections::BTreeSet;
use std::sync::Arc;

use datum_view_proto::{Camera, ColorBy, NamedView, Scene, SectionPlane};

/// The 3D view: keeps the camera, the GPU buffers and the pick structure of one scene.
pub struct Viewport {
    scene: Option<Arc<Scene>>,
}

/// Everything about HOW the scene is drawn that the app decides, given anew every frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Look {
    /// Hidden nodes, with everything below them: not drawn, not picked.
    pub hidden: BTreeSet<u32>,
    /// What the user selected: drawn strongly marked, visible through other material.
    pub selected: Vec<Marked>,
    /// What the pointer is over: drawn lightly marked.
    pub hovered: Option<Marked>,
    /// Nodes the agent marked.
    pub highlight: BTreeSet<u32>,
    pub color_by: ColorBy,
    /// The cut view, with filled caps in the colour of the cut part.
    pub section: Option<SectionPlane>,
    /// The scene is older than the source: drawn greyed.
    pub stale: bool,
    /// Measurement lines and labels, drawn over everything.
    pub dimensions: Vec<Dimension>,
}

/// Something marked in the view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Marked {
    /// All faces below a node.
    Node(u32),
    Face(u32),
    Edge(u32),
    Point([f64; 3]),
}

/// A measurement drawn in the view: a line from `a` to `b` with its text.
#[derive(Clone, Debug, PartialEq)]
pub struct Dimension {
    pub a: [f64; 3],
    pub b: [f64; 3],
    pub text: String,
}

/// What the pointer met: always on the visible side of the cut plane and never on a hidden
/// part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub face: u32,
    /// `scene.faces[face].node`.
    pub node: u32,
    /// On the surface, mm.
    pub point: [f64; 3],
    /// What a measurement would take here; corners win over edges, edges over the face.
    pub snap: Snap,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Snap {
    Corner([f64; 3]),
    Edge(u32),
    Face(u32),
}

/// A click (a press and release without a drag).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Click {
    /// `None`: the background.
    pub hit: Option<Hit>,
    pub alt: bool,
    pub shift: bool,
    pub double: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ViewportOutput {
    pub hover: Option<Hit>,
    pub click: Option<Click>,
    /// The user moved the camera this frame.
    pub camera_moved: bool,
}

impl Default for Viewport {
    fn default() -> Self {
        Self::new()
    }
}

impl Viewport {
    pub fn new() -> Self {
        Viewport { scene: None }
    }

    /// Show another scene. The camera stays where it is, except for the first scene, which
    /// is framed.
    pub fn set_scene(&mut self, scene: Arc<Scene>) {
        self.scene = Some(scene);
    }

    /// Draw into the rest of `ui` and report what the pointer did.
    pub fn ui(&mut self, ui: &mut egui::Ui, _look: &Look) -> ViewportOutput {
        let size = ui.available_size();
        ui.allocate_exact_size(size, egui::Sense::click_and_drag());
        ViewportOutput::default()
    }

    pub fn camera(&self) -> Option<Camera> {
        None
    }

    /// Move the camera (animated).
    pub fn set_camera(&mut self, _camera: Camera) {}

    /// Look from a standard direction at the box of `nodes` (empty: everything that is not
    /// in `look.hidden`).
    pub fn look_from(&mut self, _view: NamedView, _nodes: &[u32], _look: &Look) {}
}
