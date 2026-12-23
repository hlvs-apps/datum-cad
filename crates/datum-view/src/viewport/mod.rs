//! The 3D view as an egui widget.
//!
//! ```text
//! Scene ─► model   (once per scene: triangles by face, bodies; a BVH per body, when needed)
//! Look  ─► Shown   (hidden and cut away) ─► Section (outline per body)
//!            │                                 │
//! pointer ─► pick ◄────────────────────────────┤   on the CPU, against what is drawn
//!            ▼                                 ▼
//!          Hit / Snap                        render ─► texture ─► image in the Ui
//!                                            gizmo, overlay: painted over it by egui
//! ```
//!
//! The picture is drawn again only when something it shows has changed.
//!
//! | Input | Does |
//! |---|---|
//! | right drag | turn as in Rhino: freely about the axes of the screen, around the middle of the picture |
//! | Shift + right drag, one finger on a touch screen | turn as in Fusion: around the point under the pointer, Z stays up (Firefox keeps the first for itself, see [`crate::buttons`]) |
//! | middle drag, Shift + left drag | move |
//! | left drag | nothing, and it is no click |
//! | two fingers on a touchpad | move |
//! | Shift + two fingers on a touchpad | turn around the point under the pointer |
//! | wheel, pinch | zoom to the pointer |
//! | Shift + wheel | move |
//! | two fingers on a touch screen | move and zoom |
//! | finger held on something | a click with Shift |
//! | click on the view cube | look from that face, edge or corner |
//! | drag on the view cube | turn around the middle of the picture |
//! | drag on the arrow of the cut | move the plane; with Shift finely, Esc puts it back |
//!
//! While points are measured ([`Look::pointing`]) a click means the point [`snap`] finds. There
//! Shift keeps to an axis, Alt switches snapping off, and Cmd (elsewhere Ctrl) goes through the
//! model onto the construction plane.
//!
//! Two fingers pressed on a touchpad are the right button, and so is Ctrl + the left one on a
//! Mac. [`crate::scroll`] tells two fingers that are not pressed from a wheel.

mod arrow;
mod border;
mod bvh;
mod camera;
pub mod exact;
mod gizmo;
pub mod live;
mod marks;
pub(crate) mod math;
mod model;
mod overlay;
pub mod palette;
mod pick;
pub mod plane;
mod render;
mod section;
pub mod snap;

/// Small solids to test with, shared with the example.
#[cfg(test)]
#[path = "../../examples/viewport/demo.rs"]
mod demo;
#[cfg(test)]
mod model_tests;
#[cfg(test)]
mod snap_tests;
#[cfg(test)]
mod tests;

pub use arrow::{CutArrow, Pull, PullStep, Reading};
pub use camera::Covered;
pub use palette::{node_colors, palette_color};

use std::collections::BTreeSet;
use std::sync::Arc;

use datum_view_proto::{Arrangement, Camera, ColorBy, NamedView, Scene, SectionPlane};
use egui::{pos2, Color32, PointerButton, Pos2, Rect, Sense, TextureId, Vec2};
use egui_wgpu::wgpu;

use camera::{Motion, View};
use marks::{CapColor, Marks};
use math::{along, Aabb, Vec3};
use model::{Apart, Model, Shown};
use pick::Picker;
use plane::Plane;
use render::{Layer, Renderer, Shot, Theme};
use section::Section;
use snap::{Aim, Aimed, Keys, Spot};

use crate::scroll::{self, Act, Gestures, Scrolling};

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
    /// With a `section`: the arrow to move it with.
    pub arrow: Option<CutArrow>,
    /// The scene is older than the source: drawn greyed.
    pub stale: bool,
    /// Measurement lines and labels, drawn over everything.
    pub dimensions: Vec<Dimension>,
    /// The grid on the construction plane.
    pub grid: Option<Grid>,
    /// Points are being measured.
    pub pointing: Option<Pointing>,
    /// So many points along the edges are under the app's tools and panels. Whatever is framed
    /// stays clear of them, and so does the view cube of the panels.
    pub covered: Covered,
    /// And so many along the lower one: what is framed is above them.
    pub below: f32,
    /// So far under the upper edge the view cube is, to be clear of the app's tools.
    pub cube_down: f32,
    /// There is no room for it between the app's cards.
    pub no_cube: bool,
    /// The view cube fades while nobody needs it.
    pub quiet: bool,
}

impl Look {
    /// Without what only makes sense while every body is in its place.
    fn of_displaced(&self) -> Look {
        Look {
            section: None,
            arrow: None,
            dimensions: Vec::new(),
            pointing: None,
            ..self.clone()
        }
    }

    /// What of the view is between the panels that lie over it.
    fn open(&self, view: Rect) -> Rect {
        let Covered { left, right, .. } = self.covered;
        Rect::from_x_y_ranges(view.left() + left..=view.right() - right, view.y_range())
    }

    /// Where the view cube goes, in its corner.
    fn beside_the_tools(&self, view: Rect) -> Rect {
        let mut open = self.open(view);
        open.min.y += self.cube_down;
        open
    }

    /// Whether the faces, edges and caps get the same colours and marks.
    fn colors_like(&self, other: &Look) -> bool {
        self.cuts_like(other)
            && self.selected == other.selected
            && self.hovered == other.hovered
            && self.highlight == other.highlight
            && self.color_by == other.color_by
    }

    fn cuts_like(&self, other: &Look) -> bool {
        self.hidden == other.hidden && self.section == other.section
    }
}

/// Something marked in the view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Marked {
    /// All faces below a node.
    Node(u32),
    Face(u32),
    Edge(u32),
    /// In space, where it is in the design.
    Point([f64; 3]),
    /// The same on something below a node: it goes along with the body of that.
    PointOn {
        node: u32,
        at: [f64; 3],
    },
}

/// A measurement drawn in the view.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Dimension {
    pub shape: Shape,
    /// At least two.
    pub points: Vec<[f64; 3]>,
    pub text: String,
    /// Drawn strongly, a line also with the steps along X, Y and Z it is made of.
    pub marked: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Shape {
    /// From the first point to the second.
    #[default]
    Line,
    /// Along all of them.
    Path,
    /// At the second point, between the first and the third.
    Angle,
}

/// The construction plane as it is drawn.
#[derive(Clone, Debug, PartialEq)]
pub struct Grid {
    pub plane: Plane,
    pub name: String,
    /// The user put it on something: then it is seen on the face it lies on. Else what stands
    /// on the plane covers it.
    pub on_top: bool,
}

/// The measurement of points that is going on.
#[derive(Clone, Debug, PartialEq)]
pub struct Pointing {
    pub aim: Aim,
    pub shape: Shape,
    /// The points it has so far.
    pub points: Vec<[f64; 3]>,
    /// All of them are exact.
    pub sure: bool,
    /// The line of `aim` goes straight up from the construction plane: the next click sets the
    /// height.
    pub lifting: bool,
}

/// What the pointer met: always on the visible side of the cut plane and never on a hidden
/// part. On a filled cap it is the part that was cut: `point` lies on the cut plane and
/// `face` is the face of that part whose cut line is nearest, so next to a bore it is the
/// bore.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub face: u32,
    /// `scene.faces[face].node`.
    pub node: u32,
    /// On the surface, mm.
    pub point: [f64; 3],
    /// What a measurement would take here; corners win over edges, edges over the face.
    pub snap: Snap,
    /// It is a filled cap that was met, not the face itself.
    pub cut: bool,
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
    /// The point to measure from, while that is what clicks are for.
    pub spot: Option<Spot>,
    /// It was on the text of this one of [`Look::dimensions`].
    pub label: Option<usize>,
    pub alt: bool,
    pub shift: bool,
    /// Cmd on a Mac, Ctrl elsewhere.
    pub command: bool,
    pub double: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ViewportOutput {
    /// `None` also while the camera moves, and while points are measured.
    pub hover: Option<Hit>,
    /// The point a click would take, while points are measured.
    pub spot: Option<Spot>,
    /// The one of [`Look::dimensions`] whose text the pointer is on.
    pub label: Option<usize>,
    pub click: Option<Click>,
    /// The user moved the camera this frame.
    pub camera_moved: bool,
    /// They chose this side on the view cube.
    pub side: Option<NamedView>,
    /// The user has hold of the arrow on the cut plane. Then there is no hover and no click.
    pub pull: Option<Pull>,
    /// The pointer is on this node of the [`EarlyBodies`], and whether it was clicked. Then there
    /// is no hover, no spot and no click.
    pub early: Option<(u32, bool)>,
}

/// Bodies of a build that still runs, drawn in the place of older ones until its scene is there.
/// They hide what is behind them, but nothing can be picked from them: they belong to no scene yet.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EarlyBodies {
    /// Nothing but these bodies, each a node of its own.
    pub scene: Arc<Scene>,
    /// By its nodes: the node of the shown scene that the body takes the place of, and the colour.
    /// `None`: a body the shown scene does not have.
    pub instead_of: Vec<Option<u32>>,
}

/// Zoom per point of scrolling. A notch of a wheel arrives as about 40 points natively and
/// as 100 to 120 in a browser; either way it zooms by about a fifth.
const ZOOM_PER_POINT: f64 = if cfg!(target_arch = "wasm32") {
    1.0 / 600.0
} else {
    1.0 / 220.0
};

/// For so many seconds after a pinch a tap is the first one: longer than egui waits for a second.
const AFTER_PINCH: f64 = 0.4;

/// The 3D view: keeps the camera, the GPU buffers and the pick structure of one scene.
pub struct Viewport {
    gpu: Option<Gpu>,
    /// Shown instead of the picture.
    trouble: Option<String>,
    model: Option<Model>,
    early: Option<Early>,
    /// Counts scenes, so nothing computed for one is used for the next.
    scene_count: u64,
    camera: View,
    motion: Option<(Motion, By)>,
    framing: Framing,
    /// Everything was framed, and nobody has moved the camera since.
    fitted: bool,
    middle: Option<Middle>,
    /// Of the widget in points, once it was shown.
    size: Option<[f64; 2]>,
    /// Where the widget and the whole window were in the last frame.
    place: Option<(Rect, Rect)>,
    drag: Option<Drag>,
    /// Two fingers were on the touch screen since the first one came down.
    several: bool,
    /// When that was so last, seconds.
    pinched: f64,
    /// The left button is, or was last, held as the right one: pressed with Ctrl on a Mac.
    ctrl_press: bool,
    /// What the user says they scroll with.
    scrolling: Scrolling,
    gestures: Gestures,
    /// What two fingers on a touchpad, or Shift and the wheel, have hold of.
    held: Option<Drag>,
    /// Where the bodies stand, what is not there yet, and what a step is about.
    arrangement: Arrangement,
    seen: Option<Seen>,
    hover: Option<Hovered>,
    aimed: Option<Aiming>,
    /// Where the texts of the dimensions were painted.
    labels: Vec<Rect>,
    stand: arrow::Stand,
    /// The last picture's inputs; the picture is still good while they stay the same.
    drawn: Option<Shot>,
}

struct Gpu {
    state: egui_wgpu::RenderState,
    renderer: Renderer,
    picture: Option<TextureId>,
}

/// Who moves the camera.
#[derive(Clone, Copy, PartialEq)]
enum By {
    User,
    App,
}

enum Framing {
    /// No scene with anything in it was shown yet.
    Never,
    /// Look from there at these points as soon as the size of the widget is known.
    Wanted(View, Vec<Vec3>),
    Done,
}

#[derive(Clone, Copy)]
enum Drag {
    /// Around the point under the pointer.
    Orbit {
        pivot: Vec3,
    },
    /// Freely around the middle of the picture.
    Tumble {
        pivot: Vec3,
    },
    Pan {
        grabbed: Vec3,
    },
}

/// What a drag of the view is to do.
#[derive(Clone, Copy)]
enum Hold {
    Orbit,
    Tumble,
    Pan,
}

/// How deep the point lies that the model turns around in the middle of the picture. As Rhino's
/// camera target it is the middle of what was framed, stays the same from one turn to the next,
/// and is looked for anew once something else has moved the camera.
#[derive(Clone, Copy)]
struct Middle {
    /// It holds as long as the camera is this one.
    camera: View,
    /// As deep as this.
    deep: Vec3,
}

/// What follows from the scene and the look.
struct Seen {
    look: Look,
    shown: Shown,
    section: Option<Section>,
}

struct Early {
    model: Model,
    instead_of: Vec<Option<u32>>,
    /// Of its own model, once [`Viewport::seen`] is there.
    seen: Option<(Shown, Option<Section>)>,
}

struct Hovered {
    pos: Pos2,
    size: [f64; 2],
    camera: View,
    hit: Option<Hit>,
}

/// The point under the pointer, and what it was found for.
struct Aiming {
    pos: Pos2,
    size: [f64; 2],
    camera: View,
    aim: Aim,
    keys: Keys,
    found: Aimed,
}

impl Default for Viewport {
    fn default() -> Self {
        Self::new()
    }
}

impl Viewport {
    /// Without a graphics device: the camera and picking work, and a note stands where the
    /// picture would be. [`Viewport::attach_gpu`] gives it one.
    pub fn new() -> Self {
        Viewport {
            gpu: None,
            trouble: None,
            model: None,
            early: None,
            scene_count: 0,
            camera: View::default(),
            motion: None,
            framing: Framing::Never,
            fitted: false,
            middle: None,
            size: None,
            place: None,
            drag: None,
            several: false,
            pinched: f64::NEG_INFINITY,
            ctrl_press: false,
            scrolling: Scrolling::Auto,
            gestures: Gestures::default(),
            held: None,
            arrangement: Arrangement::default(),
            seen: None,
            hover: None,
            aimed: None,
            labels: Vec::new(),
            stand: arrow::Stand::default(),
            drawn: None,
        }
    }

    pub fn set_scrolling(&mut self, scrolling: Scrolling) {
        self.scrolling = scrolling;
    }

    /// Draw with this device from now on: `eframe::CreationContext::wgpu_render_state` or
    /// `eframe::Frame::wgpu_render_state`, cloned. Call it once, before the first frame.
    pub fn attach_gpu(&mut self, state: egui_wgpu::RenderState) {
        let mut renderer = Renderer::new(&state.device, &state.queue);
        if let Some(model) = &self.model {
            self.trouble = renderer.set_model(Layer::Scene, model).err();
        }
        if let Some(early) = &self.early {
            let _ = renderer.set_model(Layer::Early, &early.model);
        }
        self.seen = None;
        self.drawn = None;
        self.gpu = Some(Gpu {
            state,
            renderer,
            picture: None,
        });
    }

    /// Let the bodies stand like this from the next picture on, until another arrangement or scene
    /// comes: an empty one puts everything in its place. What it hides is hidden besides
    /// [`Look::hidden`], what it marks gets a colour of its own.
    ///
    /// While [`Self::displaced`] the view shows neither a cut nor measurements, whatever the look
    /// says: both speak of the design, where the bodies are not.
    pub fn set_arrangement(&mut self, arrangement: &Arrangement) {
        if self.arrangement == *arrangement {
            return;
        }
        let before = std::mem::replace(&mut self.arrangement, arrangement.clone());
        if arrangement.displaces() {
            self.set_early(None);
        }
        self.hover = None;
        self.aimed = None;
        self.drawn = None;
        let only_moved = before.hidden == arrangement.hidden
            && before.marked == arrangement.marked
            && before.displaces()
            && arrangement.displaces();
        match (&self.model, &mut self.seen) {
            // As for every picture of something that moves: the colours stay as they are.
            (Some(model), Some(seen)) if only_moved => {
                seen.shown.apart = Apart::new(model, arrangement);
                if let Some(gpu) = &mut self.gpu {
                    let apart = seen.shown.apart.as_ref();
                    gpu.renderer.set_poses(Layer::Scene, apart);
                }
            }
            _ => self.seen = None,
        }
    }

    /// Whether some body is not in its place. What is seen of it is then not where it is in the
    /// design; [`Hit::point`] and [`Hit::snap`] say where that is.
    pub fn displaced(&self) -> bool {
        self.arrangement.displaces()
    }

    /// Show another scene, everything in its place. The camera stays where it is, except for the
    /// first scene, which is framed.
    pub fn set_scene(&mut self, scene: Arc<Scene>) {
        let same = |model: &mut Model| model.renamed(&scene);
        let model = match self.model.take_if(same) {
            // The graphics device has all of it, but may know the bodies by other numbers.
            Some(model) => {
                if let Some(gpu) = &mut self.gpu {
                    gpu.renderer.set_bodies(Layer::Scene, &model);
                }
                model
            }
            None => {
                let model = Model::after(scene, self.model.as_ref());
                // Not both in memory while the new one goes to the graphics device.
                self.model = None;
                if let Some(gpu) = &mut self.gpu {
                    self.trouble = gpu.renderer.set_model(Layer::Scene, &model).err();
                }
                model
            }
        };
        self.set_early(None);
        self.scene_count += 1;
        self.arrangement = Arrangement::default();
        // The next build is where the last one was. Another model may be somewhere else, and must
        // not swing around a point outside of it.
        self.middle = self.middle.filter(|m| model.bounds.holds(m.deep));
        self.seen = None;
        self.hover = None;
        self.aimed = None;
        self.labels.clear();
        self.drag = None;
        self.drawn = None;
        if matches!(self.framing, Framing::Never) && !model.bounds.is_empty() {
            self.framing = Framing::Wanted(self.camera, corners(&model, None, None));
        }
        self.model = Some(model);
    }

    /// Show finished bodies of the build that runs, in place of all that were shown before. The
    /// scene stays what it is, and so does the camera; the next scene ends this.
    ///
    /// None while [`Self::displaced`]: nobody knows yet where a new body would stand there.
    pub fn set_early(&mut self, bodies: Option<EarlyBodies>) {
        let bodies = bodies.filter(|_| !self.displaced());
        if bodies.is_none() && self.early.is_none() {
            return;
        }
        let before = self.early.take();
        self.early = bodies.map(|b| Early {
            model: Model::after(b.scene, before.as_ref().map(|e| &e.model)),
            instead_of: b.instead_of,
            seen: None,
        });
        if let Some(gpu) = &mut self.gpu {
            match &self.early {
                // A layer that does not fit the device stays empty, and the old bodies with it.
                Some(early) => {
                    let set = gpu.renderer.set_model(Layer::Early, &early.model);
                    self.early = self.early.take().filter(|_| set.is_ok());
                }
                None => gpu.renderer.clear(Layer::Early),
            }
        }
        self.seen = None;
        self.hover = None;
        self.aimed = None;
        self.drawn = None;
    }

    /// Draw into the rest of `ui` and report what the pointer did.
    pub fn ui(&mut self, ui: &mut egui::Ui, look: &Look) -> ViewportOutput {
        let mut out = ViewportOutput::default();
        let (rect, response) = ui.allocate_exact_size(
            ui.available_size().max(Vec2::splat(1.0)),
            Sense::click_and_drag(),
        );
        let size = [f64::from(rect.width()), f64::from(rect.height())];
        self.size = Some(size);
        if let Framing::Wanted(view, points) = &self.framing {
            let mut view = *view;
            let deep = framed(&mut view, points, size, look);
            self.middle = deep.map(|deep| Middle { camera: view, deep });
            self.camera = view;
            self.motion = None;
            self.framing = Framing::Done;
            self.fitted = true;
        }
        let in_place = self.displaced().then(|| look.of_displaced());
        let look = in_place.as_ref().unwrap_or(look);
        self.follow(rect, ui.ctx().content_rect(), look);
        // The arrow comes before all else: this very picture shows the plane where it puts it.
        let mut pulling = self.stand.held();
        out.pull = self.pull(ui, &response, rect, look);
        pulling |= self.stand.held();
        let pulled = out.pull.zip(look.section).map(|(pull, plane)| Look {
            section: Some(SectionPlane {
                offset: pull.offset,
                ..plane
            }),
            ..look.clone()
        });
        let look = pulled.as_ref().unwrap_or(look);
        self.look_at(look);

        let now = ui.input(|i| i.time);
        if let Some((motion, by)) = &mut self.motion {
            let (view, arrived) = motion.step(now);
            self.camera = view;
            out.camera_moved |= *by == By::User;
            if arrived {
                self.motion = None;
            }
            ui.ctx().request_repaint();
        }

        // The cube lies over the picture, so it is asked first.
        let cube = gizmo::area(look.beside_the_tools(rect)).filter(|_| !look.no_cube);
        let mut zone = None;
        if let Some(area) = cube {
            let r = ui.interact(area, response.id.with("view cube"), Sense::click_and_drag());
            if r.dragged() {
                let d = r.drag_delta();
                let pivot = self.pivot_without_hit(size);
                self.stop();
                self.camera.orbit([f64::from(d.x), f64::from(d.y)], pivot);
                out.camera_moved = true;
            } else if let Some(pos) = r.hover_pos() {
                zone = gizmo::zone_at(&self.camera, area, pos);
                if let Some(z) = zone {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
                    if r.clicked() {
                        let mut to = self.goal().looking_from(gizmo::direction(z));
                        self.frame(&mut to, &self.corners_shown(&[], look), size, look);
                        self.travel(to, By::User);
                        self.fitted = true;
                        out.camera_moved = true;
                        out.side = camera::side(gizmo::direction(z));
                        ui.ctx().request_repaint();
                    }
                }
            }
        }

        let at = |p: Pos2| [f64::from(p.x - rect.min.x), f64::from(p.y - rect.min.y)];
        let mac = ui.ctx().os().is_mac();
        let pressed = ui.input(|i| {
            i.raw.events.iter().rev().find_map(|e| match e {
                egui::Event::PointerButton {
                    button: PointerButton::Primary,
                    pressed: true,
                    modifiers,
                    ..
                } => Some(*modifiers),
                _ => None,
            })
        });
        // As it was when pressed: the key may be let go before the button.
        if let Some(keys) = pressed {
            self.ctrl_press = mac && keys.ctrl;
        }
        if pulling {
            // A wheel that turns meanwhile is heard, and does nothing with a button held.
            self.scroll(ui, None, size, look.covered);
        } else {
            out.camera_moved |= self.navigate(ui, &response, size, look.covered, &at);
        }
        self.place_arrow(ui, rect, size, look);

        let clicked = response.interact_pointer_pos().map(at);
        let on_arrow = pulling || clicked.is_some_and(|p| self.stand.grabs(p));
        // A touch screen has no Shift. While points are measured there is nothing to add.
        // And a finger that rests while another one zooms means nothing by it, to the end.
        let (several, touching) = ui.input(|i| {
            (
                i.multi_touch().is_some(),
                i.any_touches() || i.pointer.any_down(),
            )
        });
        let several = several || self.several;
        self.several = several && touching;
        if several {
            self.pinched = now;
        }
        // egui counts what the resting finger did as a click, the first of two.
        let double = response.double_clicked() && now - self.pinched > AFTER_PINCH;
        let held = response.long_touched() && look.pointing.is_none();
        let click = (response.clicked_by(PointerButton::Primary) || held) && !several;
        if click && !self.ctrl_press && !on_arrow {
            out.early = clicked.and_then(|p| Some((self.early_at(p, size)?, true)));
        }
        if click && !self.ctrl_press && !on_arrow && out.early.is_none() {
            let modifiers = ui.input(|i| i.modifiers);
            let hit = clicked.and_then(|p| self.pick(p, size));
            let label = (response.interact_pointer_pos()).and_then(|p| self.label_at(p, look));
            let aim = look.pointing.as_ref().filter(|_| label.is_none());
            let found = aim.zip(clicked).and_then(|(p, pos)| {
                let found = self.picker(size)?.spot(pos, &p.aim, keys(ui));
                found.spot
            });
            out.click = Some(Click {
                hit,
                spot: found,
                label,
                alt: modifiers.alt,
                shift: modifiers.shift || held,
                command: modifiers.command,
                double,
            });
            // What the click changes is drawn in the next frame.
            ui.ctx().request_repaint();
        }

        let moving = response.dragged() || self.motion.is_some() || self.gestures.touching();
        let pointer = response.hover_pos().filter(|_| zone.is_none() && !moving);
        let over_arrow = pointer.is_some_and(|p| self.stand.grabs(at(p)));
        let pointer = pointer.filter(|_| !over_arrow && !pulling);
        out.label = pointer.and_then(|p| self.label_at(p, look));
        if let Some(on) = pointer.and_then(|p| self.early_at(at(p), size)) {
            out.early.get_or_insert((on, false));
        }
        let pointer = pointer.filter(|_| out.early.is_none());
        let pointer_at = pointer;
        let free = pointer.filter(|_| out.label.is_none());
        self.aim(free, moving, at, size, look, keys(ui));
        out.spot = free.and_then(|_| self.aimed.as_ref()?.found.spot);
        if out.label.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        } else if look.pointing.is_some() && free.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        }
        // Looking for a point finds all there is to find.
        let pointer = pointer.filter(|_| look.pointing.is_none());
        let before = self.hover.as_ref().and_then(|h| h.hit);
        match pointer {
            None => self.hover = None,
            Some(pos) => {
                let current = self
                    .hover
                    .as_ref()
                    .is_some_and(|h| h.pos == pos && h.camera == self.camera && h.size == size);
                if !current {
                    self.hover = Some(Hovered {
                        pos,
                        size,
                        camera: self.camera,
                        hit: self.pick(at(pos), size),
                    });
                }
            }
        }
        out.hover = self.hover.as_ref().and_then(|h| h.hit);
        if before.map(|h| (h.face, h.snap)) != out.hover.map(|h| (h.face, h.snap)) {
            // The app answers with another look, which is drawn in the next frame.
            ui.ctx().request_repaint();
        }

        let dark = ui.visuals().dark_mode;
        let painter = ui.painter_at(rect);
        self.paint_picture(&painter, rect, dark, look);
        self.paint_overlay(&painter, rect, size, dark, look);
        self.paint_aim(&painter, rect, size, dark, look, pointer_at);
        self.paint_arrow(&painter, rect, look, over_arrow, dark);
        if let Some(grid) = &look.grid {
            live::grid_name(
                &painter,
                look.open(rect),
                cube,
                grid,
                &self.camera,
                size,
                dark,
            );
        }
        if let Some(area) = cube {
            let near = response
                .hover_pos()
                .is_some_and(|p| area.expand(60.0).contains(p));
            let clear = !look.quiet || near || moving;
            let t = (ui.ctx()).animate_bool(response.id.with("view cube is clear"), clear);
            let mut painter = painter;
            painter.multiply_opacity(egui::lerp(0.5..=1.0, t));
            gizmo::paint(&painter, &self.camera, area, dark, zone);
        }
        // The picture is there. What the pointer will need is made a little at a time, about a
        // hundredth of a second each, while nothing moves.
        let moves = moving || pulling || out.camera_moved;
        let some = 20_000;
        if !moves && self.model.as_ref().is_some_and(|m| m.prepare(some)) {
            ui.ctx().request_repaint();
        }
        out
    }

    /// The early body that is the first thing at a position of the view.
    fn early_at(&self, pos: [f64; 2], size: [f64; 2]) -> Option<u32> {
        let early = self.early.as_ref()?;
        let (shown, section) = early.seen.as_ref()?;
        let on = Picker {
            model: &early.model,
            shown,
            section: section.as_ref(),
            view: &self.camera,
            size,
        };
        let ray = self.camera.ray(pos, size);
        let deep = on.depth(&ray);
        let behind = self.picker(size).map_or(f64::INFINITY, |p| p.depth(&ray));
        let hit = on
            .pick(pos)
            .filter(|_| deep.is_finite() && deep <= behind)?;
        Some(hit.node)
    }

    /// The text of a dimension at a place of the window. While a measurement is open a text is
    /// in nobody's way.
    fn label_at(&self, pos: Pos2, look: &Look) -> Option<usize> {
        let open = |p: &Pointing| !p.points.is_empty() || p.lifting;
        if look.pointing.as_ref().is_none_or(open) {
            return None;
        }
        self.labels.iter().position(|r| r.contains(pos))
    }

    /// Find the point under the pointer. While the view moves the last one stays, so the line
    /// to it does not flicker.
    fn aim(
        &mut self,
        pointer: Option<Pos2>,
        moving: bool,
        at: impl Fn(Pos2) -> [f64; 2],
        size: [f64; 2],
        look: &Look,
        keys: Keys,
    ) {
        let Some(p) = &look.pointing else {
            self.aimed = None;
            return;
        };
        let Some(pos) = pointer else {
            if !moving {
                self.aimed = None;
            }
            return;
        };
        let same = |a: &Aiming| {
            a.pos == pos
                && a.size == size
                && a.camera == self.camera
                && a.aim == p.aim
                && a.keys == keys
        };
        if self.aimed.as_ref().is_some_and(same) {
            return;
        }
        let found = self.picker(size).map(|k| k.spot(at(pos), &p.aim, keys));
        self.aimed = found.map(|found| Aiming {
            pos,
            size,
            camera: self.camera,
            aim: p.aim,
            keys,
            found,
        });
    }

    /// Where the camera stands; during an animated move, where it is right now. `None`
    /// before anything was framed.
    pub fn camera(&self) -> Option<Camera> {
        matches!(self.framing, Framing::Done).then(|| self.camera.to_camera())
    }

    /// Where the camera will stand when an animated move is over.
    pub fn heads_for(&self) -> Option<Camera> {
        self.camera().map(|_| self.goal().to_camera())
    }

    /// Move the camera (animated). A camera without a direction or size is ignored. The
    /// opening angle is fixed: of a perspective camera `target`, `height` and the direction
    /// to `eye` count, and the eye is put at the distance that gives this height.
    pub fn set_camera(&mut self, camera: Camera) {
        let Some(view) = View::from_camera(&camera) else {
            return;
        };
        // Seen in perspective, or no longer so, from the same place: nothing has moved.
        let now = self.goal();
        let perspective = camera.perspective;
        let there = Camera {
            perspective,
            ..now.to_camera()
        };
        if let Some(m) = self.middle.as_mut().filter(|m| m.camera == now) {
            if there == camera {
                m.camera = view;
            }
        }
        self.fitted = false;
        if self.size.is_some() && matches!(self.framing, Framing::Done) {
            self.travel(view, By::App);
        } else {
            self.camera = view;
            self.framing = Framing::Done;
        }
    }

    /// Look from a standard direction at the box of `nodes` (empty: everything that is not
    /// in `look.hidden`).
    pub fn look_from(&mut self, view: NamedView, nodes: &[u32], look: &Look) {
        let mut to = self.goal().looking_from(camera::direction(view));
        let points = self.corners_shown(nodes, look);
        match self.size {
            Some(size) if matches!(self.framing, Framing::Done) => {
                self.frame(&mut to, &points, size, look);
                self.travel(to, By::App);
                self.fitted = nodes.is_empty();
            }
            _ if points.is_empty() => self.camera = to,
            _ => self.framing = Framing::Wanted(to, points),
        }
    }

    /// Show the box of `nodes` (empty: everything that is not in `look.hidden`) without
    /// turning the camera.
    pub fn fit(&mut self, nodes: &[u32], look: &Look) {
        if let (Some(size), Framing::Done) = (self.size, &self.framing) {
            let points = self.corners_shown(nodes, look);
            let mut to = self.goal();
            self.frame(&mut to, &points, size, look);
            self.travel(to, By::App);
            self.fitted = nodes.is_empty();
        }
    }

    /// Whether everything that is not in `look.hidden` is in the picture.
    pub fn shows_all(&self, look: &Look) -> bool {
        self.size
            .is_some_and(|size| self.goal().holds(&self.corners_shown(&[], look), size))
    }

    /// Whether all of that is also clear of what lies over the picture: [`Look::covered`] and
    /// [`Look::below`].
    pub fn shows_clear(&self, look: &Look) -> bool {
        let Some(size) = self.size else {
            return false;
        };
        let view = self.goal();
        let Covered { left, right, top } = look.covered;
        let [left, right, top, below] = [left, right, top, look.below].map(f64::from);
        self.corners_shown(&[], look).iter().all(|p| {
            view.project(*p, size).is_some_and(|[x, y]| {
                let across = left - 0.5 <= x && x <= size[0] - right + 0.5;
                across && top - 0.5 <= y && y <= size[1] - below + 0.5
            })
        })
    }

    /// The widget got another size or place in the window.
    ///
    /// The height often changes a little without anybody asking for it, when the message grows by
    /// a line or a notice appears: then the model stays where it is, above all under the pointer.
    /// Otherwise what is in the middle stays there and the model grows with the height. Either
    /// way what was all in the picture stays all in the picture, and where it was fitted to the
    /// widget it is again.
    ///
    /// When all panels go at once or come back, the model is first drawn where it was, and from
    /// there it glides.
    fn follow(&mut self, rect: Rect, window: Rect, look: &Look) {
        let Some((old, old_window)) = self.place.replace((rect, window)) else {
            return;
        };
        if old == rect || !matches!(self.framing, Framing::Done) {
            return;
        }
        let size = |r: Rect| [f64::from(r.width()), f64::from(r.height())];
        let (from, to) = (size(old), size(rect));
        let points = self.corners_shown(&[], look);
        let held = self.goal().holds(&points, from);
        let little = (to[1] - from[1]).abs() < 0.25 * to[1].max(from[1]);
        let a_line = window == old_window && old.x_range() == rect.x_range() && little;
        if a_line {
            let d = rect.center() - old.center();
            let mut middle = self.middle;
            let mut stay = |view: &mut View| {
                let known = middle.as_mut().filter(|m| m.camera == *view);
                view.stay_put(from, to, [f64::from(d.x), f64::from(d.y)]);
                if let Some(m) = known {
                    m.camera = *view;
                }
            };
            stay(&mut self.camera);
            if let Some((motion, by)) = self.motion {
                let mut goal = motion.goal();
                stay(&mut goal);
                self.motion = Some((Motion::new(self.camera, goal), by));
            }
            self.middle = middle;
        }
        let mut goal = self.goal();
        let mut fitted = goal;
        framed(&mut fitted, &points, from, look);
        // Parts may have been hidden meanwhile: then it is not what one sees.
        let fitted = self.fitted && !a_line && held && goal.is_about(&fitted);
        if fitted || held && !goal.holds(&points, to) {
            self.frame(&mut goal, &points, to, look);
        }
        let all_panels = window == old_window && !a_line && (0..2).all(|k| from[k] != to[k]);
        if all_panels {
            let d = rect.center() - old.center();
            (self.camera).stay_put(from, to, [f64::from(d.x), f64::from(d.y)]);
        } else if fitted && self.motion.is_none() {
            // At once: it goes along with the edges of the window.
            self.camera = goal;
        }
        if goal != self.goal() || all_panels {
            self.motion = Some((Motion::new(self.camera, goal), By::App));
        }
    }

    /// Let `view` show `points`, to go there.
    fn frame(&mut self, view: &mut View, points: &[Vec3], size: [f64; 2], look: &Look) {
        if let Some(deep) = framed(view, points, size, look) {
            self.middle = Some(Middle {
                camera: *view,
                deep,
            });
        }
    }

    /// Where the camera will be when it stands still.
    fn goal(&self) -> View {
        self.motion.as_ref().map_or(self.camera, |(m, _)| m.goal())
    }

    fn travel(&mut self, to: View, by: By) {
        self.drag = None;
        self.gestures.stop();
        self.motion = Some((Motion::new(self.camera, to), by));
    }

    /// The user takes over: an animated move ends where it is.
    fn stop(&mut self) {
        self.motion = None;
        self.fitted = false;
    }

    /// Corners of the boxes of what is to be framed: `nodes`, or everything visible when
    /// they name nothing that can be seen.
    fn corners_shown(&self, nodes: &[u32], look: &Look) -> Vec<Vec3> {
        let Some(model) = &self.model else {
            return Vec::new();
        };
        let shown = shown(model, &look.hidden, None, &self.arrangement);
        if !nodes.is_empty() {
            let wanted = model.at_or_below(|n| nodes.contains(&n));
            let c = corners(model, Some(&shown), Some(&wanted));
            if !c.is_empty() {
                return c;
            }
        }
        let c = corners(model, Some(&shown), None);
        if c.is_empty() {
            corners(model, None, None)
        } else {
            c
        }
    }

    /// Recompute what depends on the look, as far as it changed.
    fn look_at(&mut self, look: &Look) {
        let Some(model) = &self.model else {
            return;
        };
        let before = self.seen.as_ref().map(|s| &s.look);
        if before.is_some_and(|l| l.colors_like(look)) {
            return;
        }
        let same_geometry = before.is_some_and(|l| l.cuts_like(look));
        let (shown, section) = match self.seen.take() {
            Some(s) if same_geometry => (s.shown, s.section),
            _ => {
                let mut hidden = look.hidden.clone();
                if let Some(early) = &mut self.early {
                    let gone = model.at_or_below(|n| look.hidden.contains(&n));
                    let is_gone = |old: &Option<u32>| old.is_some_and(|n| gone[n as usize]);
                    let nodes = (0u32..).zip(&early.instead_of);
                    let nodes = nodes
                        .filter(|(_, old)| is_gone(old))
                        .map(|(n, _)| n)
                        .collect();
                    let shown = Shown::new(&early.model, &nodes, look.section.as_ref());
                    let section = Section::new(&early.model, &shown);
                    early.seen = Some((shown, section));
                    hidden.extend(early.instead_of.iter().flatten());
                }
                let cut = look.section.as_ref();
                let shown = shown(model, &hidden, cut, &self.arrangement);
                let section = Section::new(model, &shown);
                self.hover = None;
                self.aimed = None;
                (shown, section)
            }
        };
        if let Some(gpu) = &mut self.gpu {
            let renderer = &mut gpu.renderer;
            let paint = Paint {
                colors: &|by| node_colors(&model.scene, by),
                flips: &marks::flips(model),
                moving: &self.arrangement.marked,
            };
            let seen = (&shown, section.as_ref());
            upload_look(renderer, Layer::Scene, model, seen, look, &paint);
            let early = self.early.as_ref();
            if let Some((early, (shown, section))) = early.and_then(|e| Some((e, e.seen.as_ref()?)))
            {
                let paint = Paint {
                    // A body is one thing here, whatever its steps are coloured like otherwise.
                    colors: &|by| {
                        let by = if by == ColorBy::Plain {
                            by
                        } else {
                            ColorBy::Part
                        };
                        early
                            .like_the_old(&(paint.colors)(by), &node_colors(&early.model.scene, by))
                    },
                    flips: &early.like_the_old(paint.flips, &marks::flips(&early.model)),
                    moving: &[],
                };
                // The marks are about nodes of the scene.
                let plain = Look {
                    color_by: look.color_by,
                    ..Look::default()
                };
                let seen = (shown, section.as_ref());
                upload_look(renderer, Layer::Early, &early.model, seen, &plain, &paint);
            }
        }
        self.drawn = None;
        self.seen = Some(Seen {
            look: look.clone(),
            shown,
            section,
        });
    }

    fn picker(&self, size: [f64; 2]) -> Option<Picker<'_>> {
        let seen = self.seen.as_ref()?;
        Some(Picker {
            model: self.model.as_ref()?,
            shown: &seen.shown,
            section: seen.section.as_ref(),
            view: &self.camera,
            size,
        })
    }

    fn pick(&self, pos: [f64; 2], size: [f64; 2]) -> Option<Hit> {
        self.picker(size)?.pick(pos)
    }

    /// The surface point at a position of the view.
    fn surface_point(&self, pos: [f64; 2], size: [f64; 2]) -> Option<Vec3> {
        let ray = self.camera.ray(pos, size);
        Some(ray.at(self.picker(size)?.surface(&ray)?.t))
    }

    /// What to turn around when the pointer is on the background: what is in the middle of
    /// the picture, so a detail one looks at stays in view.
    fn pivot_without_hit(&self, size: [f64; 2]) -> Vec3 {
        let middle = [0.5 * size[0], 0.5 * size[1]];
        if let Some(p) = self.surface_point(middle, size) {
            return p;
        }
        // On the line of sight, as deep as the middle of the scene.
        let Some(model) = self.model.as_ref().filter(|m| !m.bounds.is_empty()) else {
            return self.camera.target;
        };
        let c = self.bounds(model).center();
        let deep = math::dot(math::sub(c, self.camera.target), self.camera.back);
        math::along(self.camera.target, self.camera.back, deep)
    }

    /// The point under the pointer for zooming and moving; on the background a point as
    /// deep as the target.
    fn grab(&self, pos: [f64; 2], size: [f64; 2]) -> Vec3 {
        self.surface_point(pos, size).unwrap_or_else(|| {
            let ray = self.camera.ray(pos, size);
            let down = -math::dot(ray.dir, self.camera.back);
            let t = math::dot(math::sub(ray.origin, self.camera.target), self.camera.back) / down;
            ray.at(t)
        })
    }

    fn zoom_limits(&self) -> [f64; 2] {
        let bounds = self.model.as_ref().map(|m| self.bounds(m));
        let s = bounds.map_or(1.0, |b| model::size_of(&b));
        [s * 1e-4, s * 50.0]
    }

    /// Around everything, where it stands.
    fn bounds(&self, model: &Model) -> Aabb {
        let apart = self.seen.as_ref().and_then(|s| s.shown.apart.as_ref());
        apart.map_or(model.bounds, |a| a.bounds)
    }

    /// Drags, wheel and gestures. Whether the camera moved.
    fn navigate(
        &mut self,
        ui: &egui::Ui,
        response: &egui::Response,
        size: [f64; 2],
        covered: Covered,
        at: &impl Fn(Pos2) -> [f64; 2],
    ) -> bool {
        let before = self.camera;
        let touch = ui.input(egui::InputState::multi_touch);
        if let Some(t) = touch.filter(|_| response.contains_pointer() || response.dragged()) {
            // Two fingers: the first one's drag must not turn the model as well.
            self.drag = None;
            self.stop();
            let anchor = self.grab(at(t.center_pos), size);
            self.camera.pan(
                [
                    f64::from(t.translation_delta.x),
                    f64::from(t.translation_delta.y),
                ],
                anchor,
                size,
            );
            let limits = self.zoom_limits();
            self.camera.zoom(f64::from(t.zoom_delta), anchor, limits);
            return self.camera != before;
        }

        if response.drag_started() {
            let (origin, shift, touch) = ui.input(|i| {
                let origin = i.pointer.press_origin();
                (origin, i.modifiers.shift, i.any_touches())
            });
            let pos = origin.or(response.interact_pointer_pos()).map(at);
            let left = response.drag_started_by(PointerButton::Primary);
            let right = response.drag_started_by(PointerButton::Secondary);
            let hold = if right || (left && self.ctrl_press) {
                // With Shift it is what two fingers do with Shift.
                Some(if shift { Hold::Orbit } else { Hold::Tumble })
            } else if left && touch {
                // A touch screen has no other button to turn with.
                Some(if shift { Hold::Pan } else { Hold::Orbit })
            } else if left {
                shift.then_some(Hold::Pan)
            } else {
                Some(Hold::Pan)
            };
            self.drag = hold
                .zip(pos)
                .map(|(hold, pos)| self.take_hold(hold, pos, size, covered));
            if self.drag.is_some() {
                self.stop();
            }
            // Egui waits a few points before it calls it a drag. Catch up, so what was
            // grabbed is under the pointer.
            if let (Some(drag), Some(d)) = (self.drag, response.total_drag_delta()) {
                self.apply(drag, d - response.drag_delta(), size);
            }
        }
        if response.dragged() {
            if let Some(drag) = self.drag {
                self.apply(drag, response.drag_delta(), size);
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            }
        } else if self.drag.take().is_some() {
            // The pivot mark goes away.
            ui.ctx().request_repaint();
        }

        let over = response.hover_pos().filter(|_| response.contains_pointer());
        self.scroll(ui, over.map(at), size, covered);
        self.camera != before
    }

    /// Begin to turn or to move the model at a position of the view.
    fn take_hold(&self, hold: Hold, pos: [f64; 2], size: [f64; 2], covered: Covered) -> Drag {
        match hold {
            Hold::Orbit => Drag::Orbit {
                pivot: self
                    .surface_point(pos, size)
                    .unwrap_or_else(|| self.pivot_without_hit(size)),
            },
            Hold::Tumble => Drag::Tumble {
                pivot: self.middle(size, covered),
            },
            Hold::Pan => Drag::Pan {
                grabbed: self.grab(pos, size),
            },
        }
    }

    /// The point in the middle of what one sees of the picture, see [`Middle`].
    fn middle(&self, size: [f64; 2], covered: Covered) -> Vec3 {
        let at = covered.middle(size);
        let deep = match self.middle.filter(|m| m.camera == self.camera) {
            Some(m) => m.deep,
            // Where the things are that one looks at, so that they stay in view.
            None => (self.surface_point(at, size)).unwrap_or_else(|| self.pivot_without_hit(size)),
        };
        self.camera.level_with(deep, at, size)
    }

    fn apply(&mut self, drag: Drag, d: Vec2, size: [f64; 2]) {
        let d = [f64::from(d.x), f64::from(d.y)];
        match drag {
            Drag::Orbit { pivot } => self.camera.orbit(d, pivot),
            Drag::Tumble { pivot } => {
                self.camera.tumble(d, pivot);
                self.middle = Some(Middle {
                    camera: self.camera,
                    deep: pivot,
                });
            }
            Drag::Pan { grabbed } => self.camera.pan(d, grabbed, size),
        }
    }

    /// The wheel and two fingers on a touchpad. `pos`: of the pointer, if it is over the view.
    fn scroll(&mut self, ui: &egui::Ui, pos: Option<[f64; 2]>, size: [f64; 2], covered: Covered) {
        let (step, scrolled, zoomed) = ui.input_mut(|i| {
            let height = size[1] as f32;
            let down = i.pointer.any_down();
            let step = self.gestures.step(
                &i.raw.events,
                i.time,
                self.scrolling,
                pos.is_some(),
                down,
                height,
            );
            let scrolled = match pos {
                Some(_) => std::mem::take(&mut i.smooth_scroll_delta).y,
                None => 0.0,
            };
            (step, scrolled, i.zoom_delta())
        });
        if self.gestures.live() {
            // The frame that ends it: then counts again what the pointer is over.
            let end = std::time::Duration::from_secs_f64(scroll::PAUSE + 0.01);
            ui.ctx().request_repaint_after(end);
        }
        if step.fresh || !self.gestures.live() {
            self.held = None;
        }
        match (step.act, pos) {
            (Some(act @ (Act::Move | Act::Turn)), _) if step.by != Vec2::ZERO => {
                self.stop();
                let hold = match act {
                    Act::Turn => Hold::Orbit,
                    _ => Hold::Pan,
                };
                self.held = self
                    .held
                    .or_else(|| Some(self.take_hold(hold, pos?, size, covered)));
                if let Some(held) = self.held {
                    self.apply(held, step.by, size);
                }
            }
            (Some(Act::Zoom), Some(pos)) => {
                let factor = f64::from(zoomed) * (f64::from(scrolled) * ZOOM_PER_POINT).exp();
                self.zoom(factor, pos, size);
            }
            (Some(Act::Pinch), Some(pos)) => self.zoom(step.pinch.into(), pos, size),
            _ => {}
        }
    }

    fn zoom(&mut self, factor: f64, pos: [f64; 2], size: [f64; 2]) {
        if factor != 1.0 {
            self.stop();
            let anchor = self.grab(pos, size);
            let limits = self.zoom_limits();
            self.camera.zoom(factor, anchor, limits);
        }
    }

    fn paint_picture(&mut self, painter: &egui::Painter, rect: Rect, dark: bool, look: &Look) {
        let ppp = painter.ctx().pixels_per_point();
        // On whole pixels, so the picture is shown exactly as drawn.
        let min = [rect.min.x, rect.min.y].map(|x| (x * ppp).round());
        let max = [rect.max.x, rect.max.y].map(|x| (x * ppp).round());
        let size = [0, 1].map(|k| (max[k] - min[k]).max(1.0) as u32);
        let place = Rect::from_min_max(
            pos2(min[0] / ppp, min[1] / ppp),
            pos2(max[0] / ppp, max[1] / ppp),
        );

        let mut trouble = self.trouble.clone();
        match &mut self.gpu {
            None => trouble = Some("The 3D view has no graphics device.".into()),
            Some(gpu) => {
                let shot = Shot {
                    view: self.camera,
                    size,
                    pixels_per_point: ppp,
                    dark,
                    stale: look.stale,
                    cut: self.seen.as_ref().and_then(|s| s.shown.cut),
                    grid: look.grid.as_ref().map(|g| (g.plane, g.on_top)),
                };
                if self.drawn != Some(shot) || gpu.picture.is_none() {
                    if gpu.draw(&shot) {
                        self.drawn = Some(shot);
                    } else {
                        trouble = Some(format!(
                            "The 3D view is too large for the graphics device ({} x {} pixels).",
                            size[0], size[1]
                        ));
                    }
                }
                if let Some(id) = gpu.picture.filter(|_| self.drawn == Some(shot)) {
                    let all = Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
                    painter.image(id, place, all, Color32::WHITE);
                }
            }
        }
        if let Some(text) = trouble {
            if self.drawn.is_none() {
                let [r, g, b] = Theme::new(dark).bottom;
                painter.rect_filled(rect, 0, Color32::from_rgb(r, g, b));
            }
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                text,
                egui::FontId::proportional(14.0),
                if dark { Color32::WHITE } else { Color32::BLACK },
            );
        }
    }

    fn paint_overlay(
        &mut self,
        painter: &egui::Painter,
        rect: Rect,
        size: [f64; 2],
        dark: bool,
        look: &Look,
    ) {
        let sheet = live::Sheet {
            painter,
            rect,
            size,
            view: self.camera,
            dark,
        };
        let on_screen = |p: Vec3| sheet.at(p);
        let theme = Theme::new(dark);
        // The marked one last, over the others.
        let mut labels = vec![Rect::NOTHING; look.dimensions.len()];
        for marked in [false, true] {
            for (d, label) in look.dimensions.iter().zip(&mut labels) {
                if d.marked == marked {
                    *label = sheet.dimension(d).unwrap_or(Rect::NOTHING);
                }
            }
        }
        self.labels = labels;
        let hovered = look.hovered.iter().map(|m| (m, false));
        for (m, strong) in hovered.chain(look.selected.iter().map(|m| (m, true))) {
            let point = match *m {
                Marked::Point(at) => Some(at),
                Marked::PointOn { node, at } => Some(self.standing(node, at)),
                Marked::Node(_) | Marked::Face(_) | Marked::Edge(_) => None,
            };
            if let Some(p) = point {
                if let Some(at) = on_screen(p) {
                    let color = if strong {
                        theme.selected
                    } else {
                        theme.hovered
                    };
                    overlay::point(painter, at, color, strong);
                }
            }
        }
        if let Some(Drag::Orbit { pivot } | Drag::Tumble { pivot }) = self.drag.or(self.held) {
            if let Some(at) = on_screen(pivot) {
                overlay::pivot(painter, at, dark);
            }
        }
    }

    /// Where a point of the design that belongs to `node` is seen.
    fn standing(&self, node: u32, p: Vec3) -> Vec3 {
        let apart = self.seen.as_ref().and_then(|s| s.shown.apart.as_ref());
        let model = self.model.as_ref();
        let stood = model.zip(apart).and_then(|(m, a)| a.body_of(m, node));
        let pose = stood.and_then(|s| s.pose);
        pose.map_or(p, |(pose, _)| pose.point(p))
    }

    /// The measurement that is going on.
    fn paint_aim(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        size: [f64; 2],
        dark: bool,
        look: &Look,
        pointer: Option<Pos2>,
    ) {
        let Some(p) = &look.pointing else {
            return;
        };
        let sheet = live::Sheet {
            painter,
            rect,
            size,
            view: self.camera,
            dark,
        };
        let found = self.aimed.as_ref().map_or(Aimed::default(), |a| a.found);
        sheet.pointing(p, &found, pointer);
    }
}

/// What the keys that are held mean while points are measured.
fn keys(ui: &egui::Ui) -> Keys {
    ui.input(|i| Keys {
        axis: i.modifiers.shift,
        free: i.modifiers.alt,
        plane: i.modifiers.command,
        touch: i.any_touches(),
    })
}

impl Gpu {
    /// `false` when the device cannot make a picture of this size.
    fn draw(&mut self, shot: &Shot) -> bool {
        let Some((_, view, fresh)) = self.renderer.picture(shot.size) else {
            return false;
        };
        let device = &self.state.device;
        let nearest = wgpu::FilterMode::Nearest;
        match self.picture {
            None => {
                let mut egui = self.state.renderer.write();
                self.picture = Some(egui.register_native_texture(device, view, nearest));
            }
            Some(id) if fresh => {
                let mut egui = self.state.renderer.write();
                egui.update_egui_texture_from_wgpu_texture(device, view, nearest, id);
            }
            Some(_) => {}
        }
        self.renderer.draw(shot);
        true
    }
}

impl Drop for Gpu {
    fn drop(&mut self) {
        if let Some(id) = self.picture {
            self.state.renderer.write().free_texture(&id);
        }
    }
}

/// What can be seen of the model with its bodies as they stand. A cut goes through the design, so
/// there is none while they are not in their places.
fn shown(
    model: &Model,
    hidden: &BTreeSet<u32>,
    cut: Option<&SectionPlane>,
    arrangement: &Arrangement,
) -> Shown {
    let hidden: BTreeSet<u32> = hidden.iter().chain(&arrangement.hidden).copied().collect();
    let apart = Apart::new(model, arrangement);
    let cut = cut.filter(|_| apart.is_none());
    Shown {
        apart,
        ..Shown::new(model, &hidden, cut)
    }
}

/// The corners of the boxes of all faces that are `shown` and below a `wanted` node.
fn corners(model: &Model, shown: Option<&Shown>, wanted: Option<&[bool]>) -> Vec<Vec3> {
    model
        .scene
        .faces
        .iter()
        .enumerate()
        .filter(|(i, f)| {
            shown.is_none_or(|s| s.faces[*i])
                && wanted.is_none_or(|w| w.get(f.node as usize) == Some(&true))
                && !model.face_box[*i].is_empty()
        })
        .flat_map(|(i, _)| {
            let corners = model.face_box[i].corners();
            let apart = shown.and_then(|s| s.apart.as_ref());
            match apart.and_then(|a| a.bodies[model.face_slot[i] as usize].pose) {
                Some((pose, _)) => corners.map(|c| pose.point(c)),
                None => corners,
            }
        })
        .collect()
}

impl Early {
    /// By its nodes: what the body it takes the place of has, or its own.
    fn like_the_old<T: Copy>(&self, old: &[T], own: &[T]) -> Vec<T> {
        let of = |(instead, own): (&Option<u32>, &T)| {
            let old = instead.and_then(|n| old.get(n as usize));
            *old.unwrap_or(own)
        };
        self.instead_of.iter().zip(own).map(of).collect()
    }
}

/// How the nodes of a layer look.
struct Paint<'a> {
    colors: &'a dyn Fn(ColorBy) -> Vec<[u8; 3]>,
    /// [`marks::flips`]
    flips: &'a [bool],
    /// The nodes that a mounting step moves.
    moving: &'a [u32],
}

/// Send the colours, marks and caps of a look to the renderer.
fn upload_look(
    renderer: &mut Renderer,
    layer: Layer,
    model: &Model,
    (shown, section): (&Shown, Option<&Section>),
    look: &Look,
    paint: &Paint<'_>,
) {
    renderer.set_poses(layer, shown.apart.as_ref());
    let mut nodes = [Vec::new(), Vec::new()];
    let mut faces = [Vec::new(), Vec::new()];
    let mut edges = [Vec::new(), Vec::new()];
    let hovered = look.hovered.iter().map(|m| (0, m));
    for (k, m) in hovered.chain(look.selected.iter().map(|m| (1, m))) {
        match m {
            Marked::Node(n) => nodes[k].push(*n),
            Marked::Face(f) => faces[k].push(*f),
            Marked::Edge(e) => edges[k].push(*e),
            // Painted over the picture.
            Marked::Point(_) | Marked::PointOn { .. } => {}
        }
    }
    let marked: Vec<u32> = look.highlight.iter().copied().collect();
    let marks = Marks {
        hovered_nodes: &nodes[0],
        selected_nodes: &nodes[1],
        hovered_faces: &faces[0],
        selected_faces: &faces[1],
        hovered_edges: &edges[0],
        selected_edges: &edges[1],
        marked_nodes: &marked,
        moving_nodes: paint.moving,
    };
    let states = marks::states(model, shown, &(paint.colors)(look.color_by), &marks);
    renderer.set_states(layer, model, &states);

    let caps: Vec<CapColor> = section.map_or_else(Vec::new, |s| {
        // By part even when the faces are coloured by step: a cap belongs to no step.
        let by = match look.color_by {
            ColorBy::Plain => ColorBy::Plain,
            ColorBy::Part | ColorBy::Feature => ColorBy::Part,
        };
        marks::cap_colors(model, s, &(paint.colors)(by), paint.flips, &marks)
    });
    renderer.set_caps(layer, section, &caps);
}

/// Let `view` show `points` in what of the picture is free, and return the middle of them.
fn framed(view: &mut View, points: &[Vec3], size: [f64; 2], look: &Look) -> Option<Vec3> {
    // As in a picture that ends where the free part does, and then the rest is added below it.
    let below = f64::from(look.below).clamp(0.0, 0.5 * size[1]);
    let high = (size[1] - below).max(1.0);
    let middle = view.frame(points, [size[0], high], look.covered)?;
    let k = view.height / high;
    view.target = along(view.target, view.up, -0.5 * below * k);
    view.height = k * size[1].max(1.0);
    Some(middle)
}
