//! Pictures of a backend's shapes: the coloured drawings, and those whose colours a legend names.
//!
//! ```text
//! shapes ──► display meshes (the backend) ──► scene ──► renderer ──► RGB bytes
//! ```
//!
//! A picture is the same for the same shapes on the same machine. Another graphics driver may
//! round a shade or place the edge of a line differently.

use std::collections::BTreeSet;
use std::sync::Arc;

use datum_core::draw::ViewPicture;
use datum_core::geom::display::DisplayMesh;
use datum_core::geom::{BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use datum_view_proto::{Camera, FaceRun, Node, NodeRole, Placed, Scene, SectionPlane};

use crate::camera::{Covered, View, FIT_MARGIN};
use crate::kernel;
use crate::marks::{self, flag, CapColor, Marks};
use crate::math::{dot, finite, length, sub, wide, Vec3};
use crate::model::{Model, Shown};
use crate::offscreen::{self, Device};
use crate::palette::palette_color;
use crate::render::{Layer, Renderer, Shot, Theme};
use crate::section::Section;

/// A shape to draw, with one colour per face ordinal of its display mesh (a single entry colours
/// the whole shape, cut surfaces too).
#[derive(Clone, Debug, PartialEq)]
pub struct IdColored {
    pub shape: Handle,
    pub colors: Vec<[u8; 3]>,
}

/// Where a picture looks from. The projection is always parallel, the background white.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderView {
    /// Direction the camera looks along.
    pub direction: [f64; 3],
    /// Page-up.
    pub up: [f64; 3],
    /// The point at the picture's centre and the picture's height in mm. `None` fits everything
    /// drawn.
    pub frame: Option<([f64; 3], f64)>,
    /// Material on the positive side of the plane `normal · p = offset` is cut away. The cut
    /// surface of a closed body is filled: with the shape's colour when it has just one, else
    /// (no face is there) with the background when `flat`, grey when shaded. `frame: None`
    /// still fits the uncut shapes.
    pub clip: Option<([f64; 3], f64)>,
    /// Flat: every pixel has exactly its face's colour (no light, no anti-aliasing), so a
    /// legend can be matched to pixels. Otherwise shaded, with black face borders.
    pub flat: bool,
}

const BACKGROUND: [u8; 3] = [255; 3];
/// The cut surface of a shape with a colour per face in a shaded picture.
const CUT_GREY: [u8; 3] = [150; 3];

/// A face whose normal is as good as at a right angle to the line of sight is seen edge on.
const EDGE_ON: f64 = 1e-3;

/// A picture that fits everything is so many times as large as what is on it.
const MARGIN: f64 = 1.05;

/// Draws the shapes of ONE backend. What it meshed stays for the next picture of the same shapes,
/// so another view of them costs little.
pub struct Painter {
    device: &'static Device,
    renderer: Renderer,
    /// The solids of the shape that was shaded last.
    solids: Option<(Handle, Vec<Handle>)>,
    loaded: Option<Loaded>,
}

/// The shapes that are on the graphics device.
struct Loaded {
    shapes: Vec<Handle>,
    deflection: f64,
    model: Model,
    /// How many faces each shape has.
    faces: Vec<usize>,
}

fn failed(what: impl Into<String>) -> GeometryError {
    GeometryError::new(what).with_code("E0471")
}

impl Painter {
    /// The error names what to install where there is no graphics device.
    pub fn new() -> GeometryResult<Painter> {
        let device = offscreen::device().map_err(failed)?;
        let renderer = offscreen::checked(&device.device, || {
            Renderer::new(&device.device, &device.queue)
        });
        Ok(Painter {
            device,
            renderer: renderer.map_err(failed)?,
            solids: None,
            loaded: None,
        })
    }

    /// The shaded picture a drawing wants of one of its views (`datum_core::draw::Shade`).
    pub fn render_view<B: GeometryBackend + ?Sized>(
        &mut self,
        backend: &mut B,
        shape: Handle,
        picture: &ViewPicture,
    ) -> GeometryResult<Vec<u8>> {
        let ((x, y, z), up) = (picture.view.dir(), picture.view.up());
        let view = RenderView {
            // A drawing says where the eye is.
            direction: [-x, -y, -z],
            up: up.into(),
            frame: Some((picture.center, picture.height)),
            clip: None,
            flat: false,
        };
        self.render_shaded(backend, shape, &view, picture.w, picture.h)
    }

    /// A shaded picture of `shape` with a palette colour for each of its solids, as `w * h * 3`
    /// RGB bytes, row by row from the top.
    pub fn render_shaded<B: GeometryBackend + ?Sized>(
        &mut self,
        backend: &mut B,
        shape: Handle,
        view: &RenderView,
        w: u32,
        h: u32,
    ) -> GeometryResult<Vec<u8>> {
        if self.solids.as_ref().is_none_or(|(of, _)| *of != shape) {
            self.solids = Some((shape, backend.solids_of(shape)?));
        }
        let solids = self.solids.iter().flat_map(|(_, solids)| solids);
        let items = solids.enumerate().map(|(i, solid)| IdColored {
            shape: *solid,
            colors: vec![solid_color(i)],
        });
        let items: Vec<IdColored> = items.collect();
        let view = RenderView {
            flat: false,
            ..*view
        };
        self.render_ids(backend, &items, &view, w, h)
    }

    /// A picture of shapes with a colour per face, as `w * h * 3` RGB bytes, row by row from the
    /// top.
    pub fn render_ids<B: GeometryBackend + ?Sized>(
        &mut self,
        backend: &mut B,
        items: &[IdColored],
        view: &RenderView,
        w: u32,
        h: u32,
    ) -> GeometryResult<Vec<u8>> {
        let mut camera = camera(view, w, h)?;
        let cut = clip(view)?;
        let shapes: Vec<Handle> = items.iter().map(|i| i.shape).collect();
        let deflection = deflection(backend, &shapes, view, h)?;
        self.load(backend, shapes, deflection)?;
        let Some(loaded) = &self.loaded else {
            return Err(GeometryError::new("nothing to draw"));
        };
        let model = &loaded.model;

        let mut faces: Vec<[u8; 3]> = Vec::with_capacity(model.scene.faces.len());
        for (i, (item, count)) in items.iter().zip(&loaded.faces).enumerate() {
            match item.colors[..] {
                [one] => faces.extend(std::iter::repeat_n(one, *count)),
                _ if item.colors.len() == *count => faces.extend(&item.colors),
                _ => {
                    let colors = item.colors.len();
                    let why = format!("shape {i} has {count} faces but {colors} colours");
                    return Err(GeometryError::new(why));
                }
            }
        }

        let mut shown = Shown::new(model, &BTreeSet::new(), cut.as_ref());
        // An open surface has no inside to fill.
        for node in shown.nodes.iter_mut().skip(1).step_by(2) {
            *node = false;
        }
        let section = Section::new(model, &shown);
        let mut states = marks::states(model, &shown, &[], &Marks::default());
        for (state, outline) in states.edges.iter_mut().zip(outlines(model, camera.back)) {
            state[3] |= if outline { flag::OUTLINE } else { 0 };
        }
        for (state, [r, g, b]) in states.faces.iter_mut().zip(faces) {
            (state[0], state[1], state[2]) = (r, g, b);
        }
        // A cut runs through material, where no face is: the shape's colour if it has just one,
        // else a colour that names no face.
        let filled = items.iter().map(|item| match item.colors[..] {
            [one] => one,
            _ if view.flat => BACKGROUND,
            _ => CUT_GREY,
        });
        let filled: Vec<[u8; 3]> = filled.flat_map(|c| [c, c]).collect();
        let caps: Vec<CapColor> = section.as_ref().map_or_else(Vec::new, |s| {
            let flips = marks::flips(model);
            marks::cap_colors(model, s, &filled, &flips, &Marks::default())
        });

        if view.frame.is_none() {
            let size = [w, h].map(f64::from);
            camera.frame(&model.bounds.corners(), size, Covered::default());
            camera.height *= MARGIN / FIT_MARGIN;
        }
        let shot = Shot {
            view: camera,
            size: [w, h],
            pixels_per_point: 1.0,
            theme: Theme::PAPER,
            stale: false,
            cut: shown.cut,
            grid: None,
        };
        let renderer = &mut self.renderer;
        let Device { device, queue, .. } = self.device;
        let picture = offscreen::checked(device, || {
            renderer.set_states(Layer::Scene, model, &states);
            renderer.set_caps(Layer::Scene, section.as_ref(), &caps);
            if view.flat {
                renderer.draw_flat(&shot, BACKGROUND).cloned()
            } else {
                let picture = renderer.picture(shot.size).map(|(p, ..)| p.clone());
                renderer.draw(&shot);
                picture
            }
        });
        let picture = picture.map_err(failed)?.ok_or_else(|| {
            failed(format!(
                "a picture of {w} x {h} pixels is too large for the graphics device"
            ))
        })?;
        let pixels = offscreen::read_back(device, queue, &picture).map_err(failed)?;
        Ok(pixels
            .iter()
            .flat_map(|[r, g, b, _]| [*r, *g, *b])
            .collect())
    }

    /// Have these shapes on the graphics device.
    fn load<B: GeometryBackend + ?Sized>(
        &mut self,
        backend: &mut B,
        shapes: Vec<Handle>,
        deflection: f64,
    ) -> GeometryResult<()> {
        let there = |l: &Loaded| l.shapes == shapes && l.deflection == deflection;
        if self.loaded.as_ref().is_some_and(there) {
            return Ok(());
        }
        self.loaded = None;
        let mut scene = Scene::default();
        let mut faces = Vec::with_capacity(shapes.len());
        // Two parts per shape: what of it is closed, and what is not.
        for _ in 0..2 * shapes.len() {
            scene.nodes.push(Node {
                parent: None,
                role: NodeRole::Part,
                name: String::new(),
                kind: String::new(),
                source: None,
                chain: Vec::new(),
                copy: None,
                bbox: None,
            });
        }
        let meshes = backend.display_meshes(&shapes, &|_| deflection);
        for (i, (shape, made)) in (0u32..).zip(shapes.iter().zip(meshes)) {
            let made = made?;
            faces.push(made.mesh.faces.len());
            let open = match backend.all_solid(*shape) {
                true => vec![false; made.mesh.faces.len()],
                false => open_faces(&made.mesh),
            };
            let node = |open: bool| (2 * i + u32::from(open), true);
            let (placement, boxes) = kernel::placement(&made);
            let placed = Placed {
                chunk: Default::default(),
                node: 2 * i,
                placement,
                faces: FaceRun::of(open.into_iter().map(node)),
                boxes,
            };
            let added = scene.add(kernel::shape(&made.mesh), &placed);
            added.map_err(|e| GeometryError::new(e.to_string()))?;
        }
        let model = Model::new(Arc::new(scene));
        let renderer = &mut self.renderer;
        let set = offscreen::checked(&self.device.device, || {
            renderer.set_model(Layer::Scene, &model)
        });
        set.and_then(|fits| fits).map_err(failed)?;
        self.loaded = Some(Loaded {
            shapes,
            deflection,
            model,
            faces,
        });
        Ok(())
    }
}

/// The colour of the `index`-th solid of a shape in a shaded picture: that of the viewer's palette,
/// but light, so that lines and what is drawn over it stand out as they do on paper.
pub fn solid_color(index: usize) -> [u8; 3] {
    palette_color(index).map(|c| 255 - (255 - c) / 2)
}

/// Per edge whether the part ends there for who looks from `back`: one face is seen, the other one
/// is turned away or seen edge on.
fn outlines(model: &Model, back: Vec3) -> Vec<bool> {
    let mesh = &model.scene.mesh;
    // The most a face is turned towards the viewer anywhere.
    let mut turned = vec![-1.0_f64; model.scene.faces.len()];
    for (t, f) in model.triangles.iter().zip(&model.triangle_face) {
        for v in t {
            let n = mesh
                .normals
                .get(*v as usize)
                .map_or(0.0, |n| dot(wide(*n), back));
            turned[*f as usize] = turned[*f as usize].max(n);
        }
    }
    let seen = |f: &u32| turned.get(*f as usize).is_some_and(|t| *t > EDGE_ON);
    let edges = model.scene.edges.iter();
    edges
        .map(|e| e.faces.iter().any(seen) && !e.faces.iter().all(seen))
        .collect()
}

/// The camera of a view; one without a frame is not framed yet.
fn camera(view: &RenderView, w: u32, h: u32) -> GeometryResult<View> {
    let refused = |why: &str| Err(GeometryError::new(why));
    if w == 0 || h == 0 {
        return refused("a picture is at least one pixel wide and high");
    }
    if !finite(view.up) {
        return refused("the page-up direction must be finite");
    }
    if !finite(view.direction) || length(view.direction) < 1e-9 {
        return refused("the view direction must be finite and have a length");
    }
    let (target, height) = view.frame.unwrap_or(([0.0; 3], 1.0));
    if !finite(target) || !height.is_finite() || height <= 0.0 {
        return refused("the frame's centre must be finite and its height positive");
    }
    let camera = View::from_camera(&Camera {
        eye: view.direction.map(|x| -x),
        target: [0.0; 3],
        up: view.up,
        height,
        perspective: false,
    });
    match camera {
        Some(camera) => Ok(View { target, ..camera }),
        None => refused("the picture has no camera"),
    }
}

fn clip(view: &RenderView) -> GeometryResult<Option<SectionPlane>> {
    let Some((normal, offset)) = view.clip else {
        return Ok(None);
    };
    if !finite(normal) || length(normal) < 1e-9 || !offset.is_finite() {
        return Err(GeometryError::new("the cut plane is degenerate"));
    }
    Ok(Some(SectionPlane { normal, offset }))
}

/// How far (mm) the triangles may lie from the shapes: half a pixel, so a circle looks round at any
/// zoom. In steps of four from a view of everything, so that the views around a machine share its
/// meshes, and a power of two, so that they still fit when the machine grows a little.
fn deflection<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    shapes: &[Handle],
    view: &RenderView,
    h: u32,
) -> GeometryResult<f64> {
    let mut all: Option<BBox> = None;
    for shape in shapes {
        let b = backend.measure_bbox(*shape)?;
        all = Some(all.map_or(b, |a| BBox {
            min: std::array::from_fn(|k| a.min[k].min(b.min[k])),
            max: std::array::from_fn(|k| a.max[k].max(b.max[k])),
        }));
    }
    let Some(all) = all else {
        return Err(GeometryError::new("nothing to draw"));
    };
    let mut height = 0.3 * length(sub(all.max, all.min));
    while view.frame.is_some_and(|(_, wanted)| height > wanted) {
        height /= 4.0;
    }
    let wanted = (0.5 * height / f64::from(h)).max(0.005);
    let mut d = 1.0;
    while d > wanted {
        d /= 2.0;
    }
    while 2.0 * d <= wanted {
        d *= 2.0;
    }
    Ok(d)
}

/// Per face whether it belongs to a surface with a free edge: one that ends somewhere encloses
/// nothing.
fn open_faces(mesh: &DisplayMesh) -> Vec<bool> {
    // Which face stands for all that hang together with this one.
    let mut over: Vec<usize> = (0..mesh.faces.len()).collect();
    fn top(over: &mut [usize], mut f: usize) -> usize {
        while over[f] != f {
            over[f] = over[over[f]];
            f = over[f];
        }
        f
    }
    for e in &mesh.edges {
        for pair in e.faces.windows(2) {
            let (a, b) = (pair[0] as usize, pair[1] as usize);
            let (a, b) = (top(&mut over, a), top(&mut over, b));
            over[a.max(b)] = a.min(b);
        }
    }
    let mut open = vec![false; mesh.faces.len()];
    for e in &mesh.edges {
        // (A seam has no points.)
        if let ([face], false) = (&e.faces[..], e.points.is_empty()) {
            open[top(&mut over, *face as usize)] = true;
        }
    }
    (0..open.len()).map(|f| open[top(&mut over, f)]).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::geom::display::{DisplayEdge, DisplayFace, EdgeCurve, FaceSurface};

    /// Two surfaces of two faces each; the second one has a free edge.
    #[test]
    fn a_surface_with_a_free_edge_is_open_and_its_neighbour_is_not() {
        let face = DisplayFace {
            surface: FaceSurface::Other { kind: "".into() },
            area: 1.0,
            centroid: [0.0; 3],
            bbox_min: [0.0; 3],
            bbox_max: [0.0; 3],
        };
        let edge = |faces: &[u32], seam: bool| DisplayEdge {
            curve: EdgeCurve::Other { kind: "".into() },
            length: 1.0,
            ends: [[0.0; 3]; 2],
            points: vec![[0.0; 3]; if seam { 0 } else { 2 }],
            faces: faces.into(),
            smooth: false,
        };
        let mesh = DisplayMesh {
            faces: vec![face; 4],
            edges: vec![
                edge(&[0, 2], false),
                edge(&[0], true),
                edge(&[1, 3], false),
                edge(&[3], false),
            ],
            ..DisplayMesh::default()
        };
        assert_eq!(open_faces(&mesh), [false, true, false, true]);
    }
}
