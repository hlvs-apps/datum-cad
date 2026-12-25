//! Draws the scene with wgpu into a texture of its own.
//!
//! ```text
//! pass 1 (4x MSAA)  faces · caps (stencil) · grid · silhouettes · edges  -> colour with alpha
//! pass 2 (4x MSAA)  selected / marked / hovered faces, no depth     -> mask
//! pass 3            background + colour + glow and outlines of the mask -> picture
//! ```
//!
//! A flat picture ([`Renderer::draw_flat`]) is one pass without any smoothing: faces and caps in
//! exactly their colours.
//!
//! What changes with the pointer (colours, hidden, marks) lives in two small textures with
//! one texel per face and per edge, so the mesh is uploaded once per scene. So does where the
//! bodies stand when they are not in their places, with two texels per body: the vertex shader
//! moves every point there before it does anything else with it.

use std::ops::Range;

use bytemuck::{Pod, Zeroable};
use datum_view_proto::{Curve, Scene};

use super::camera::View;
use super::marks::{flag, CapColor, States};
use super::math::*;
use super::model::{Apart, Cut, Model};
use super::plane::{spacing, Plane, FAR, FLAT};
use super::section::Section;

/// Edges are drawn this far (in points) in front of their surfaces.
pub const EDGE_LIFT: f64 = 2.0;

const COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth24PlusStencil8;
const SAMPLES: u32 = 4;
/// Of a flat picture: whole numbers, which nothing blends or rounds.
const FLAT_COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Uint;
/// Texels per row of a state texture; the shader has the same number.
const STATE_WIDTH: u32 = 2048;
/// Beyond this many separate runs of triangles, drawing everything and dropping the rest in
/// the vertex shader is cheaper than the draw calls.
const MAX_RUNS: usize = 256;

// All caps lie in one plane, and so may faces. Their depths differ only by rounding, so what
// is in front of what there is settled in the stencil buffer, which begins as `FREE | BARE`.
/// No face lies in the plane here, so caps may be drawn.
const FREE: u32 = 0x80;
/// No cap was drawn here yet.
const BARE: u32 = 0x40;
/// How often the outline of the body at hand runs around here.
const COUNT: u32 = 0x3f;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Frame {
    clip: [[f32; 4]; 4],
    right: [f32; 4],
    up: [f32; 4],
    back: [f32; 4],
    origin: [f32; 4],
    eye: [f32; 4],
    size: [f32; 4],
    cut: [f32; 4],
    flags: [f32; 4],
    edge: [f32; 4],
    selected: [f32; 4],
    marked: [f32; 4],
    hovered: [f32; 4],
    moving: [f32; 4],
    top: [f32; 4],
    bottom: [f32; 4],
    grid_u: [f32; 4],
    grid_v: [f32; 4],
    grid_normal: [f32; 4],
    grid_steps: [f32; 4],
    grid_fade: [f32; 4],
    grid_ink: [f32; 4],
    grid_x: [f32; 4],
    grid_y: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct LineVertex {
    a: [f32; 3],
    b: [f32; 3],
    edge: u32,
    /// How much room there is around the line, mm, for the shader to fade it where many
    /// lines would run together into a black patch.
    room: f32,
}

/// A triangle of a curved face; the shader draws the line across it where the surface
/// turns away from the viewer.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct CurvedTriangle {
    corners: [[f32; 3]; 3],
    normals: [[i16; 4]; 3],
    face: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct CapVertex {
    position: [f32; 3],
    color: [u8; 4],
    plane: [f32; 2],
}

/// What the corners of a mesh have, each kind of number in a buffer of its own.
const POSITION: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![0 => Float32x3];
const NORMAL: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![1 => Snorm16x4];
const FACE: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![2 => Uint32];
const MESH: [Option<wgpu::VertexBufferLayout<'static>>; 3] = [
    per(wgpu::VertexStepMode::Vertex, 12, &POSITION),
    per(wgpu::VertexStepMode::Vertex, 8, &NORMAL),
    per(wgpu::VertexStepMode::Vertex, 4, &FACE),
];

/// Of [`LineVertex`], [`CurvedTriangle`] and [`CapVertex`].
const ENDS: [wgpu::VertexAttribute; 4] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Uint32, 3 => Float32];
const LINE: [Option<wgpu::VertexBufferLayout<'static>>; 1] = [per(
    wgpu::VertexStepMode::Instance,
    std::mem::size_of::<LineVertex>(),
    &ENDS,
)];
const TRIANGLE: [wgpu::VertexAttribute; 7] = wgpu::vertex_attr_array![
    0 => Float32x3, 1 => Float32x3, 2 => Float32x3,
    3 => Snorm16x4, 4 => Snorm16x4, 5 => Snorm16x4,
    6 => Uint32,
];
const CURVED: [Option<wgpu::VertexBufferLayout<'static>>; 1] = [per(
    wgpu::VertexStepMode::Instance,
    std::mem::size_of::<CurvedTriangle>(),
    &TRIANGLE,
)];
const CORNER: [wgpu::VertexAttribute; 3] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Unorm8x4, 2 => Float32x2];
const CAP: [Option<wgpu::VertexBufferLayout<'static>>; 1] = [per(
    wgpu::VertexStepMode::Vertex,
    std::mem::size_of::<CapVertex>(),
    &CORNER,
)];

const fn per(
    step_mode: wgpu::VertexStepMode,
    stride: usize,
    attributes: &'static [wgpu::VertexAttribute],
) -> Option<wgpu::VertexBufferLayout<'static>> {
    Some(wgpu::VertexBufferLayout {
        array_stride: stride as u64,
        step_mode,
        attributes,
    })
}

/// The colours that depend on the theme, as 0 to 255.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Theme {
    pub edge: [u8; 3],
    /// How much a line covers of what is behind it, up to 1.
    pub cover: f32,
    pub selected: [u8; 3],
    pub marked: [u8; 3],
    pub hovered: [u8; 3],
    /// What a step of the mounting is about.
    pub moving: [u8; 3],
    /// How much the light is spread: 0 for one from above, 1 for one from everywhere.
    pub spread: f32,
    /// The background.
    pub top: [u8; 3],
    pub bottom: [u8; 3],
    /// The lines of the grid: how light they are, and how much they cover.
    pub grid: [f32; 2],
    /// X, Y and Z.
    pub axes: [[u8; 3]; 3],
}

impl Theme {
    /// Black lines on white, to print or to put on a drawing.
    pub const PAPER: Theme = Theme {
        edge: [0; 3],
        cover: 1.0,
        spread: 0.35,
        top: [255; 3],
        bottom: [255; 3],
        ..Theme::LIGHT
    };

    const DARK: Theme = Theme {
        edge: [14, 17, 21],
        cover: 0.9,
        selected: [36, 144, 255],
        marked: [255, 148, 28],
        hovered: [150, 205, 255],
        moving: [40, 210, 140],
        spread: 0.0,
        top: [64, 70, 79],
        bottom: [33, 37, 43],
        grid: [0.86, 0.14],
        axes: [[255, 99, 99], [116, 208, 98], [98, 160, 255]],
    };

    const LIGHT: Theme = Theme {
        edge: [30, 36, 43],
        cover: 0.9,
        selected: [0, 112, 240],
        marked: [245, 124, 0],
        hovered: [92, 170, 250],
        moving: [0, 158, 96],
        spread: 0.0,
        top: [250, 251, 253],
        bottom: [214, 221, 229],
        grid: [0.16, 0.11],
        axes: [[214, 48, 49], [42, 148, 48], [32, 98, 220]],
    };

    pub fn new(dark: bool) -> Theme {
        if dark {
            Theme::DARK
        } else {
            Theme::LIGHT
        }
    }
}

/// Everything a picture depends on besides the uploaded scene, states and caps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shot {
    pub view: View,
    /// In pixels.
    pub size: [u32; 2],
    pub pixels_per_point: f32,
    pub theme: Theme,
    pub stale: bool,
    pub cut: Option<Cut>,
    /// The plane the grid is drawn on, and whether it goes over a face in the same place.
    pub grid: Option<(Plane, bool)>,
}

struct Pipelines {
    faces: wgpu::RenderPipeline,
    caps: CapPipelines,
    grid: wgpu::RenderPipeline,
    edges: wgpu::RenderPipeline,
    outline: wgpu::RenderPipeline,
    silhouettes: wgpu::RenderPipeline,
    marked_behind: wgpu::RenderPipeline,
    marked: wgpu::RenderPipeline,
    mask: wgpu::RenderPipeline,
    compose: wgpu::RenderPipeline,
}

/// The four steps that fill the cut surfaces.
struct CapPipelines {
    flush: wgpu::RenderPipeline,
    count: wgpu::RenderPipeline,
    fill: wgpu::RenderPipeline,
    depth: wgpu::RenderPipeline,
}

/// What draws flat pictures.
struct Flat {
    faces: wgpu::RenderPipeline,
    caps: CapPipelines,
    targets: Option<FlatTargets>,
}

struct FlatTargets {
    size: [u32; 2],
    picture: wgpu::Texture,
    depth: wgpu::TextureView,
}

struct MeshBuffers {
    positions: wgpu::Buffer,
    normals: wgpu::Buffer,
    faces: wgpu::Buffer,
    indices: wgpu::Buffer,
    count: u32,
    curved: Option<wgpu::Buffer>,
    curved_count: u32,
    pieces: Option<wgpu::Buffer>,
    piece_count: u32,
    /// The pieces of edge `e` are `piece_start[e] .. piece_start[e + 1]`.
    piece_start: Vec<u32>,
    bounds: Aabb,
}

struct StateTextures {
    sizes: [u32; 2],
    faces: wgpu::Texture,
    edges: wgpu::Texture,
    /// Triangle index ranges of all marked faces.
    runs: Vec<Range<u32>>,
    marked_edges: Vec<u32>,
}

/// Which body each face and edge is of, and where the bodies stand.
struct BodyTextures {
    faces: wgpu::Texture,
    edges: wgpu::Texture,
    poses: wgpu::Texture,
    /// Around all of them where they stand, when some are not in their places.
    apart: Option<Aabb>,
}

struct CapBuffers {
    vertices: wgpu::Buffer,
    /// The faces lying in the plane, where no cap is drawn.
    flush: Range<u32>,
    /// Per body: the triangles that count, then the two that fill.
    bodies: Vec<(Range<u32>, Range<u32>)>,
    /// Two triangles over all of them.
    all: Range<u32>,
    outline: wgpu::Buffer,
    outline_count: u32,
}

struct Targets {
    size: [u32; 2],
    color_msaa: wgpu::TextureView,
    color: wgpu::TextureView,
    depth: wgpu::TextureView,
    mask_msaa: wgpu::TextureView,
    mask: wgpu::TextureView,
    picture: wgpu::Texture,
    picture_view: wgpu::TextureView,
    bind: wgpu::BindGroup,
}

/// Which of the two things that are drawn together, each with faces, edges and caps of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    Scene,
    /// The bodies of a build that still runs.
    Early,
}

struct LayerBuffers {
    mesh: Option<MeshBuffers>,
    states: StateTextures,
    bodies: BodyTextures,
    /// All of these textures.
    bind: wgpu::BindGroup,
    caps: Option<CapBuffers>,
}

pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    frame: wgpu::Buffer,
    scene_layout: wgpu::BindGroupLayout,
    compose_layout: wgpu::BindGroupLayout,
    pipelines: Pipelines,
    /// By [`Layer`].
    layers: [LayerBuffers; 2],
    targets: Option<Targets>,
    shader: wgpu::ShaderModule,
    /// Made by the first flat picture.
    flat: Option<Flat>,
}

impl Renderer {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> Renderer {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("datum viewport"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders.wgsl").into()),
        });
        let texture = |binding, visibility, sample_type| wgpu::BindGroupLayoutEntry {
            binding,
            visibility,
            ty: wgpu::BindingType::Texture {
                sample_type,
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let float = wgpu::TextureSampleType::Float { filterable: false };
        let scene_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("datum viewport scene"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                texture(1, wgpu::ShaderStages::VERTEX, wgpu::TextureSampleType::Uint),
                texture(2, wgpu::ShaderStages::VERTEX, wgpu::TextureSampleType::Uint),
                texture(3, wgpu::ShaderStages::VERTEX, wgpu::TextureSampleType::Uint),
                texture(4, wgpu::ShaderStages::VERTEX, wgpu::TextureSampleType::Uint),
                texture(5, wgpu::ShaderStages::VERTEX, float),
            ],
        });
        let compose_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("datum viewport compose"),
            entries: &[
                texture(0, wgpu::ShaderStages::FRAGMENT, float),
                texture(1, wgpu::ShaderStages::FRAGMENT, float),
            ],
        });
        let frame = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("datum viewport frame"),
            size: std::mem::size_of::<Frame>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let pipelines = pipelines(device, &shader, &scene_layout, &compose_layout);
        let layers = [(); 2].map(|()| {
            let states = state_textures(device, [1, 1]);
            let bodies = body_textures(device, queue, [&[], &[]], 1);
            LayerBuffers {
                mesh: None,
                bind: scene_textures(device, &scene_layout, &frame, &states, &bodies),
                states,
                bodies,
                caps: None,
            }
        });
        Renderer {
            device: device.clone(),
            queue: queue.clone(),
            frame,
            scene_layout,
            compose_layout,
            pipelines,
            layers,
            targets: None,
            shader,
            flat: None,
        }
    }

    fn layer(&mut self, layer: Layer) -> &mut LayerBuffers {
        &mut self.layers[layer as usize]
    }

    /// Draw nothing in this layer any more.
    pub fn clear(&mut self, layer: Layer) {
        let layer = self.layer(layer);
        layer.mesh = None;
        layer.caps = None;
        layer.states.runs.clear();
    }

    /// Upload a scene's geometry. An error (for the user) leaves the layer empty.
    pub fn set_model(&mut self, layer: Layer, model: &Model) -> Result<(), String> {
        self.clear(layer);
        self.set_bodies(layer, model);
        let m = &model.scene.mesh;

        let mut face_of = vec![0u32; m.positions.len()];
        for (t, f) in model.triangles.iter().zip(&model.triangle_face) {
            for v in t {
                face_of[*v as usize] = *f;
            }
        }
        // Two bytes per component are exact to 0.002 degrees, in two thirds of the memory.
        let normals: Vec<[i16; 4]> = (0..m.positions.len())
            .map(|i| {
                let n = m.normals.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
                let [x, y, z] = n.map(|c| (c.clamp(-1.0, 1.0) * 32767.0) as i16);
                [x, y, z, 0]
            })
            .collect();
        let rooms = room_around_edges(&model.scene);
        let lines: Vec<LineVertex> = model
            .pieces
            .iter()
            .map(|p| LineVertex {
                a: p.a,
                b: p.b,
                edge: p.edge,
                room: rooms[p.edge as usize],
            })
            .collect();
        let mut piece_start = vec![0u32; model.scene.edges.len() + 1];
        for p in &model.pieces {
            piece_start[p.edge as usize + 1] += 1;
        }
        for e in 0..model.scene.edges.len() {
            piece_start[e + 1] += piece_start[e];
        }

        let mut curved: Vec<CurvedTriangle> = Vec::new();
        for (t, f) in model.triangles.iter().zip(&model.triangle_face) {
            let n = t.map(|v| normals[v as usize]);
            let bent = |a: [i16; 4], b: [i16; 4]| {
                (0..3).any(|k| (i32::from(a[k]) - i32::from(b[k])).abs() > 30)
            };
            if bent(n[0], n[1]) || bent(n[1], n[2]) {
                curved.push(CurvedTriangle {
                    corners: t.map(|v| m.positions[v as usize]),
                    normals: n,
                    face: *f,
                });
            }
        }

        // Every face and edge has a texel of its own.
        let most = STATE_WIDTH as usize * self.device.limits().max_texture_dimension_2d as usize;
        if model.scene.faces.len().max(model.scene.edges.len()) > most {
            return Err(format!(
                "this model has more than the {most} faces or edges the graphics device can tell \
                 apart"
            ));
        }
        let limit = self.device.limits().max_buffer_size;
        let largest = [
            std::mem::size_of_val(&m.positions[..]),
            std::mem::size_of_val(&model.triangles[..]),
            std::mem::size_of_val(&lines[..]),
        ]
        .into_iter()
        .max()
        .unwrap_or(0) as u64;
        if largest > limit {
            return Err(format!(
                "this model is too large for the graphics device: {} triangles need a buffer of \
                 {} MB, it allows {} MB",
                model.triangles.len(),
                largest >> 20,
                limit >> 20
            ));
        }

        // The silhouettes are an extra: a mesh that just fits is drawn without them.
        if std::mem::size_of_val(&curved[..]) as u64 > limit {
            curved.clear();
        }

        let vertex = wgpu::BufferUsages::VERTEX;
        let curved_count = curved.len() as u32;
        let curved = (!curved.is_empty())
            .then(|| self.buffer("curved triangles", bytemuck::cast_slice(&curved), vertex));
        let pieces =
            (!lines.is_empty()).then(|| self.buffer("edges", bytemuck::cast_slice(&lines), vertex));
        self.layer(layer).mesh = Some(MeshBuffers {
            positions: self.buffer("positions", bytemuck::cast_slice(&m.positions), vertex),
            normals: self.buffer("normals", bytemuck::cast_slice(&normals), vertex),
            faces: self.buffer("face ids", bytemuck::cast_slice(&face_of), vertex),
            indices: self.buffer(
                "triangles",
                bytemuck::cast_slice(&model.triangles),
                wgpu::BufferUsages::INDEX,
            ),
            count: 3 * model.triangles.len() as u32,
            curved,
            curved_count,
            pieces,
            piece_count: lines.len() as u32,
            piece_start,
            bounds: model.bounds,
        });
        Ok(())
    }

    fn buffer(&self, label: &str, contents: &[u8], usage: wgpu::BufferUsages) -> wgpu::Buffer {
        // An empty buffer cannot be bound.
        let contents = match contents.is_empty() {
            true => &[0; 16],
            false => contents,
        };
        let size = contents
            .len()
            .next_multiple_of(wgpu::COPY_BUFFER_ALIGNMENT as usize);
        let buffer = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: size as u64,
            usage,
            mapped_at_creation: true,
        });
        // Of a buffer there is no memory for the device has told already.
        if let Ok(mut all) = buffer.get_mapped_range_mut(..) {
            all.slice(..contents.len()).copy_from_slice(contents);
        }
        buffer.unmap();
        buffer
    }

    fn rebind(&mut self, layer: Layer) {
        let of = &mut self.layers[layer as usize];
        let (states, bodies) = (&of.states, &of.bodies);
        let (device, layout) = (&self.device, &self.scene_layout);
        of.bind = scene_textures(device, layout, &self.frame, states, bodies);
    }

    /// Which face and edge is of which body, all of them in their places.
    pub fn set_bodies(&mut self, layer: Layer, model: &Model) {
        let slots = [&model.face_slot[..], &model.edge_slot[..]];
        let bodies = body_textures(&self.device, &self.queue, slots, model.bodies.len());
        self.layer(layer).bodies = bodies;
        self.rebind(layer);
    }

    /// Where the bodies stand; `None`: all in their places.
    pub fn set_poses(&mut self, layer: Layer, apart: Option<&Apart>) {
        let bodies = &mut self.layers[layer as usize].bodies;
        bodies.apart = apart.map(|a| a.bounds);
        let Some(apart) = apart else {
            return;
        };
        let texels = apart.bodies.iter().flat_map(|b| match b.pose {
            None => [[0.0, 0.0, 0.0, 1.0], [0.0; 4]],
            Some((pose, _)) => {
                let [x, y, z] = narrow(pose.shift);
                [pose.turn.map(|v| v as f32), [x, y, z, 1.0]]
            }
        });
        write_texels(&self.queue, &bodies.poses, texels.collect());
    }

    /// Colours and marks of all faces and edges.
    pub fn set_states(&mut self, layer: Layer, model: &Model, states: &States) {
        let sizes = [states.faces.len() as u32, states.edges.len() as u32];
        if self.layers[layer as usize].states.sizes != sizes {
            self.layer(layer).states = state_textures(&self.device, sizes);
            self.rebind(layer);
        }
        let textures = &mut self.layers[layer as usize].states;
        write_texels(&self.queue, &textures.faces, states.faces.clone());
        write_texels(&self.queue, &textures.edges, states.edges.clone());

        const ANY: u8 = flag::SELECTED | flag::HOVERED | flag::MARKED | flag::MOVING;
        let mut runs: Vec<Range<u32>> = Vec::new();
        for (f, s) in states.faces.iter().enumerate() {
            if s[3] & ANY == 0 || s[3] & flag::HIDDEN != 0 {
                continue;
            }
            let t = model.face_triangles(f as u32);
            let t = 3 * t.start..3 * t.end;
            match runs.last_mut() {
                Some(last) if last.end == t.start => last.end = t.end,
                _ if t.is_empty() => {}
                _ => runs.push(t),
            }
        }
        if runs.len() > MAX_RUNS {
            runs.clear();
            runs.push(0..3 * model.triangles.len() as u32);
        }
        textures.runs = runs;
        textures.marked_edges = states.marked_edges.clone();
    }

    /// The filled caps of the cut view, one colour per body of `section`.
    pub fn set_caps(&mut self, layer: Layer, section: Option<&Section>, colors: &[CapColor]) {
        self.layer(layer).caps = None;
        let Some(s) = section.filter(|s| !s.lines.is_empty()) else {
            return;
        };
        let mut vertices: Vec<CapVertex> = Vec::new();
        let mut bodies = Vec::new();
        let corners = |lo: [f64; 2], hi: [f64; 2]| {
            let c = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
            [0, 1, 2, 0, 2, 3].map(|k: usize| c[k])
        };
        let (mut lowest, mut highest) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for (body, look) in s.bodies.iter().zip(colors) {
            for k in 0..2 {
                lowest[k] = lowest[k].min(body.min[k]);
                highest[k] = highest[k].max(body.max[k]);
            }
            let [r, g, b] = look.color;
            let vertex = |p: [f64; 2]| CapVertex {
                position: narrow(s.point(p)),
                color: [r, g, b, look.bits],
                plane: [p[0] as f32, p[1] as f32],
            };
            let from = vertices.len() as u32;
            // A triangle from one fixed point to every piece of outline. Counted with their
            // turning direction they cancel outside of the outline, whatever its shape.
            let fixed = [body.min[0], body.min[1]];
            for l in &s.lines[body.lines.clone()] {
                vertices.extend([vertex(fixed), vertex(l.a), vertex(l.b)]);
            }
            let mid = vertices.len() as u32;
            vertices.extend(corners(body.min, body.max).map(vertex));
            bodies.push((from..mid, mid..vertices.len() as u32));
        }
        let unseen = |p: Vec3| CapVertex {
            position: narrow(p),
            color: [0; 4],
            plane: [0.0; 2],
        };
        let from = vertices.len() as u32;
        vertices.extend(corners(lowest, highest).map(|p| unseen(s.point(p))));
        let mid = vertices.len() as u32;
        vertices.extend(s.flush.iter().flatten().map(|p| unseen(*p)));
        let (all, flush) = (from..mid, mid..vertices.len() as u32);
        let outline: Vec<LineVertex> = s
            .lines
            .iter()
            .map(|l| LineVertex {
                a: narrow(s.point(l.a)),
                b: narrow(s.point(l.b)),
                edge: 0,
                room: 0.0,
            })
            .collect();
        let usage = wgpu::BufferUsages::VERTEX;
        self.layer(layer).caps = Some(CapBuffers {
            vertices: self.buffer("caps", bytemuck::cast_slice(&vertices), usage),
            flush,
            bodies,
            all,
            outline: self.buffer("cap outlines", bytemuck::cast_slice(&outline), usage),
            outline_count: outline.len() as u32,
        });
    }

    /// Whether the device can make a picture of this size.
    fn can_be(&self, size: [u32; 2]) -> bool {
        let max = self.device.limits().max_texture_dimension_2d;
        size.iter().all(|s| (1..=max).contains(s))
    }

    /// The picture [`Self::draw`] writes, and whether it is another texture than last time.
    /// `None` when the size is out of range.
    pub fn picture(
        &mut self,
        size: [u32; 2],
    ) -> Option<(&wgpu::Texture, &wgpu::TextureView, bool)> {
        if !self.can_be(size) {
            return None;
        }
        let fresh = self.targets.as_ref().is_none_or(|t| t.size != size);
        if fresh {
            self.targets = Some(targets(&self.device, &self.compose_layout, size));
        }
        self.targets
            .as_ref()
            .map(|t| (&t.picture, &t.picture_view, fresh))
    }

    /// Draw one picture. [`Self::picture`] must have been called with the same size.
    pub fn draw(&mut self, shot: &Shot) {
        let Some(targets) = self.targets.as_ref().filter(|t| t.size == shot.size) else {
            return;
        };
        // Nothing early is ever marked, and there is nothing early while bodies are displaced.
        let scene = &self.layers[Layer::Scene as usize];
        let any_marks = !scene.states.runs.is_empty();
        self.send_frame(shot, any_marks);
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("datum viewport"),
            });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("scene"),
                color_attachments: &[attachment(&targets.color_msaa, Some(&targets.color))],
                depth_stencil_attachment: Some(depth_attachment(&targets.depth)),
                ..Default::default()
            });
            pass.set_bind_group(0, &scene.bind, &[]);
            self.draw_layers(&mut pass, shot);
        }
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("marks"),
                color_attachments: &[attachment(&targets.mask_msaa, Some(&targets.mask))],
                ..Default::default()
            });
            if let Some(mesh) = scene.mesh.as_ref().filter(|_| any_marks) {
                pass.set_bind_group(0, &scene.bind, &[]);
                pass.set_pipeline(&self.pipelines.mask);
                mesh.bind(&mut pass);
                for run in &scene.states.runs {
                    pass.draw_indexed(run.clone(), 0, 0..1);
                }
            }
        }
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("compose"),
                color_attachments: &[attachment(&targets.picture_view, None)],
                ..Default::default()
            });
            pass.set_bind_group(0, &scene.bind, &[]);
            pass.set_bind_group(1, &targets.bind, &[]);
            pass.set_pipeline(&self.pipelines.compose);
            pass.draw(0..3, 0..1);
        }
        self.queue.submit([encoder.finish()]);
    }

    /// Draw a picture without light, lines or smoothing: every pixel has exactly the colour of the
    /// face or of the cap that is seen there, or `background`. What only the other pictures show
    /// (marks, a grid, a stale scene) must not be asked for. `None` when the size is out of range.
    pub fn draw_flat(&mut self, shot: &Shot, background: [u8; 3]) -> Option<&wgpu::Texture> {
        if !self.can_be(shot.size) {
            return None;
        }
        let device = &self.device;
        let flat =
            (self.flat).get_or_insert_with(|| flat(device, &self.shader, &self.scene_layout));
        if flat.targets.as_ref().is_none_or(|t| t.size != shot.size) {
            flat.targets = Some(flat_targets(device, shot.size));
        }
        self.send_frame(shot, false);
        let flat = self.flat.as_ref()?;
        let targets = flat.targets.as_ref()?;
        let [r, g, b] = background.map(f64::from);
        let mut encoder = (self.device).create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("datum flat picture"),
        });
        {
            let view = targets.picture.create_view(&Default::default());
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("flat"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color { r, g, b, a: 255.0 }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(depth_attachment(&targets.depth)),
                ..Default::default()
            });
            self.draw_faces(&mut pass, &flat.faces);
            self.draw_caps(&mut pass, &flat.caps, shot);
        }
        self.queue.submit([encoder.finish()]);
        Some(&targets.picture)
    }

    /// Tell the shaders what the picture is of.
    fn send_frame(&self, shot: &Shot, any_marks: bool) {
        let mut bounds = Aabb::EMPTY;
        let meshes = self.layers.iter().filter_map(|l| l.mesh.as_ref());
        meshes.for_each(|m| bounds.merge(&m.bounds));
        let apart = self.layers[Layer::Scene as usize].bodies.apart;
        let mut frame = frame(shot, Some(apart.unwrap_or(bounds)), any_marks);
        frame.flags[3] = f32::from(u8::from(apart.is_some()));
        self.queue
            .write_buffer(&self.frame, 0, bytemuck::bytes_of(&frame));
    }

    /// The layers that have a mesh.
    fn shown(&self) -> impl Iterator<Item = (&MeshBuffers, &LayerBuffers)> {
        (self.layers.iter()).filter_map(|l| Some((l.mesh.as_ref()?, l)))
    }

    fn draw_faces(&self, pass: &mut wgpu::RenderPass<'_>, pipeline: &wgpu::RenderPipeline) {
        for (mesh, layer) in self.shown().filter(|(mesh, _)| mesh.count > 0) {
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &layer.bind, &[]);
            mesh.bind(pass);
            pass.draw_indexed(0..mesh.count, 0, 0..1);
        }
    }

    /// The filled cut surfaces, without their outlines.
    fn draw_caps(&self, pass: &mut wgpu::RenderPass<'_>, pipelines: &CapPipelines, shot: &Shot) {
        // Seen from the kept side the caps are behind the material.
        let in_front = shot.cut.is_some_and(|c| {
            if shot.view.perspective {
                c.height(shot.view.eye()) > 0.0
            } else {
                dot(shot.view.back, c.normal) > 1e-9
            }
        });
        if !in_front {
            return;
        }
        // The caps of all layers lie in one plane and share the stencil buffer, so each step is
        // for all of them.
        let caps = || self.shown().filter_map(|(_, layer)| layer.caps.as_ref());
        pass.set_stencil_reference(FREE);
        // Whatever hides the face hides the cap in the same place too, so this needs no look at
        // the depth.
        for caps in caps() {
            pass.set_vertex_buffer(0, caps.vertices.slice(..));
            pass.set_pipeline(&pipelines.flush);
            pass.draw(caps.flush.clone(), 0..1);
        }
        for caps in caps() {
            pass.set_vertex_buffer(0, caps.vertices.slice(..));
            for (count, fill) in &caps.bodies {
                pass.set_pipeline(&pipelines.count);
                pass.draw(count.clone(), 0..1);
                pass.set_pipeline(&pipelines.fill);
                pass.draw(fill.clone(), 0..1);
            }
        }
        for caps in caps() {
            pass.set_vertex_buffer(0, caps.vertices.slice(..));
            pass.set_pipeline(&pipelines.depth);
            pass.draw(caps.all.clone(), 0..1);
        }
    }

    fn draw_layers(&self, pass: &mut wgpu::RenderPass<'_>, shot: &Shot) {
        self.draw_faces(pass, &self.pipelines.faces);
        self.draw_caps(pass, &self.pipelines.caps, shot);
        for caps in self.shown().filter_map(|(_, layer)| layer.caps.as_ref()) {
            pass.set_pipeline(&self.pipelines.outline);
            pass.set_vertex_buffer(0, caps.outline.slice(..));
            pass.draw(0..4, 0..caps.outline_count);
        }
        if shot.grid.is_some() {
            pass.set_pipeline(&self.pipelines.grid);
            pass.draw(0..3, 0..1);
        }
        for (mesh, layer) in self.shown() {
            if let Some(curved) = &mesh.curved {
                pass.set_bind_group(0, &layer.bind, &[]);
                pass.set_pipeline(&self.pipelines.silhouettes);
                pass.set_vertex_buffer(0, curved.slice(..));
                pass.draw(0..4, 0..mesh.curved_count);
            }
        }
        for (mesh, layer) in self.shown() {
            if let Some(pieces) = &mesh.pieces {
                pass.set_bind_group(0, &layer.bind, &[]);
                self.draw_edges(pass, mesh, pieces, &layer.states);
            }
        }
    }

    fn draw_edges(
        &self,
        pass: &mut wgpu::RenderPass<'_>,
        mesh: &MeshBuffers,
        pieces: &wgpu::Buffer,
        states: &StateTextures,
    ) {
        pass.set_pipeline(&self.pipelines.edges);
        pass.set_vertex_buffer(0, pieces.slice(..));
        pass.draw(0..4, 0..mesh.piece_count);

        for pipeline in [&self.pipelines.marked_behind, &self.pipelines.marked] {
            pass.set_pipeline(pipeline);
            for e in &states.marked_edges {
                let e = *e as usize;
                let (Some(from), Some(to)) = (mesh.piece_start.get(e), mesh.piece_start.get(e + 1))
                else {
                    continue;
                };
                if from == to {
                    continue;
                }
                // A shifted buffer instead of a first instance, which WebGL2 lacks.
                let stride = std::mem::size_of::<LineVertex>() as u64;
                let bytes = u64::from(*from) * stride..u64::from(*to) * stride;
                pass.set_vertex_buffer(0, pieces.slice(bytes));
                pass.draw(0..4, 0..to - from);
            }
        }
    }
}

impl MeshBuffers {
    fn bind(&self, pass: &mut wgpu::RenderPass<'_>) {
        pass.set_vertex_buffer(0, self.positions.slice(..));
        pass.set_vertex_buffer(1, self.normals.slice(..));
        pass.set_vertex_buffer(2, self.faces.slice(..));
        pass.set_index_buffer(self.indices.slice(..), wgpu::IndexFormat::Uint32);
    }
}

/// Per edge: its own size, or how wide the narrower of its faces is, whichever is less. The
/// facets of a gear tooth have long edges close to each other; a small bore has a short one.
fn room_around_edges(scene: &Scene) -> Vec<f32> {
    let width = |area: f64, length: f64| area / length.max(1e-6);
    scene
        .edges
        .iter()
        .map(|e| {
            let own = match e.curve {
                Curve::Circle { full: true, .. } => e.length / std::f64::consts::PI,
                _ => e.length,
            };
            let faces = e.faces.iter().filter_map(|f| scene.faces.get(*f as usize));
            faces.fold(own, |room, f| room.min(width(f.area, e.length))) as f32
        })
        .collect()
}

fn attachment<'a>(
    view: &'a wgpu::TextureView,
    resolve_target: Option<&'a wgpu::TextureView>,
) -> Option<wgpu::RenderPassColorAttachment<'a>> {
    Some(wgpu::RenderPassColorAttachment {
        view,
        depth_slice: None,
        resolve_target,
        ops: wgpu::Operations {
            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
            store: if resolve_target.is_some() {
                wgpu::StoreOp::Discard
            } else {
                wgpu::StoreOp::Store
            },
        },
    })
}

fn depth_attachment(view: &wgpu::TextureView) -> wgpu::RenderPassDepthStencilAttachment<'_> {
    wgpu::RenderPassDepthStencilAttachment {
        view,
        depth_ops: Some(wgpu::Operations {
            load: wgpu::LoadOp::Clear(1.0),
            store: wgpu::StoreOp::Discard,
        }),
        stencil_ops: Some(wgpu::Operations {
            load: wgpu::LoadOp::Clear(FREE | BARE),
            store: wgpu::StoreOp::Discard,
        }),
    }
}

fn frame(shot: &Shot, bounds: Option<Aabb>, any_marks: bool) -> Frame {
    let v = &shot.view;
    let size = shot.size.map(f64::from);
    let bounds = bounds.filter(|b| !b.is_empty());
    let (center, radius) = match bounds {
        Some(b) => (b.center(), 0.5 * b.diagonal()),
        None => (v.target, v.height),
    };
    // Near what is looked at, but never outside of the scene: after panning far away the
    // target says nothing about where the geometry is.
    let origin = match bounds {
        Some(b) => {
            std::array::from_fn(|k| v.target[k].clamp(f64::from(b.min[k]), f64::from(b.max[k])))
        }
        None => v.target,
    };
    // The shader subtracts the rounded origin, so everything else must too.
    let origin = wide(narrow(origin));
    let (clip, near) = v.clip_matrix(origin, size, center, radius);
    let theme = shot.theme;
    let with = |a: Vec3, w: f64| [a[0] as f32, a[1] as f32, a[2] as f32, w as f32];
    let rgba = |c: [u8; 3], a: f32| {
        let [r, g, b] = c.map(|x| f32::from(x) / 255.0);
        [r, g, b, a]
    };
    let mm_per_px = v.height / size[1];
    let ppp = f64::from(shot.pixels_per_point);
    // Hatch lines lie in the plane. Their distance follows the zoom in steps, so they do not
    // swim.
    let hatch = 2.0_f64.powf(0.5 * (2.0 * (mm_per_px * ppp * 10.0).max(1e-9).log2()).round());
    let cut = shot.cut;
    let grid = grid(shot, origin);
    Frame {
        clip,
        right: with(v.right, near),
        up: with(v.up, EDGE_LIFT * ppp),
        back: with(v.back, v.spread() / size[1]),
        origin: with(origin, mm_per_px),
        eye: with(sub(v.eye(), origin), hatch),
        size: [
            size[0] as f32,
            size[1] as f32,
            shot.pixels_per_point,
            f32::from(u8::from(any_marks)),
        ],
        cut: cut.map_or([0.0; 4], |c| with(c.normal, -c.height(origin))),
        flags: [
            f32::from(u8::from(cut.is_some())),
            cut.map_or(0.0, |c| c.eps as f32),
            f32::from(u8::from(shot.stale)),
            0.0,
        ],
        edge: rgba(theme.edge, theme.cover),
        selected: rgba(theme.selected, 1.0),
        marked: rgba(theme.marked, 1.0),
        hovered: rgba(theme.hovered, 1.0),
        moving: rgba(theme.moving, 1.0),
        top: rgba(theme.top, theme.spread),
        bottom: rgba(theme.bottom, 1.0),
        ..grid
    }
}

/// The part of the frame that is about the grid, nothing else set.
fn grid(shot: &Shot, origin: Vec3) -> Frame {
    let none = Frame::zeroed();
    let Some((plane, on_top)) = shot.grid else {
        return none;
    };
    let v = &shot.view;
    let points = shot
        .size
        .map(|s| f64::from(s) / f64::from(shot.pixels_per_point));
    let step = spacing(v, points);
    let to = sub(plane.origin, origin);
    let with = |a: Vec3, w: f64| [a[0] as f32, a[1] as f32, a[2] as f32, w as f32];
    let (along_u, along_v) = (dot(to, plane.u), dot(to, plane.v));
    let axis = |dir: Vec3| {
        let color = shot.theme.axes[plane.axis_of(dir).unwrap_or(0)];
        color.map(|x| f32::from(x) / 255.0)
    };
    let ([ur, ug, ub], [vr, vg, vb]) = (axis(plane.u), axis(plane.v));
    // Orthographic there is no horizon.
    let far = match v.perspective {
        true => FAR.map(|f| f * v.distance()),
        false => [1e30, 2e30],
    };
    let [ink, cover] = shot.theme.grid;
    Frame {
        grid_u: with(plane.u, along_u),
        grid_v: with(plane.v, along_v),
        grid_normal: with(plane.normal(), dot(to, plane.normal())),
        // Where the lines begin, less whole tens of them: far from the origin f32 would not
        // tell one line from the next.
        grid_steps: [
            along_u.rem_euclid(10.0 * step) as f32,
            along_v.rem_euclid(10.0 * step) as f32,
            step as f32,
            if on_top { 1.0 } else { -1.0 },
        ],
        grid_fade: [FLAT[0], FLAT[1], far[0], far[1]].map(|x| x as f32),
        grid_ink: [ink, ink, ink, cover],
        grid_x: [ur, ug, ub, 0.75],
        grid_y: [vr, vg, vb, 0.75],
        ..none
    }
}

fn rows(items: u32) -> u32 {
    items.div_ceil(STATE_WIDTH).max(1)
}

/// A texture the vertex shader looks things up in, by number.
fn table(
    device: &wgpu::Device,
    label: &str,
    format: wgpu::TextureFormat,
    items: usize,
) -> wgpu::Texture {
    let max = device.limits().max_texture_dimension_2d;
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: STATE_WIDTH,
            height: rows(items as u32).min(max),
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    })
}

fn state_textures(device: &wgpu::Device, sizes: [u32; 2]) -> StateTextures {
    let texture = |label, items: u32| {
        table(
            device,
            label,
            wgpu::TextureFormat::Rgba8Uint,
            items as usize,
        )
    };
    StateTextures {
        sizes,
        faces: texture("face states", sizes[0]),
        edges: texture("edge states", sizes[1]),
        runs: Vec::new(),
        marked_edges: Vec::new(),
    }
}

/// `slots`: the body of every face and edge.
fn body_textures(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    slots: [&[u32]; 2],
    bodies: usize,
) -> BodyTextures {
    let [faces, edges] = [("face bodies", slots[0]), ("edge bodies", slots[1])].map(|(l, s)| {
        let texture = table(device, l, wgpu::TextureFormat::R32Uint, s.len());
        write_texels(queue, &texture, s.to_vec());
        texture
    });
    // WebGL2 has this format without an extension, to look up, not to blend or to draw into.
    let format = wgpu::TextureFormat::Rgba32Float;
    BodyTextures {
        faces,
        edges,
        poses: table(device, "poses", format, 2 * bodies),
        apart: None,
    }
}

fn scene_textures(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
    frame: &wgpu::Buffer,
    states: &StateTextures,
    bodies: &BodyTextures,
) -> wgpu::BindGroup {
    let textures = [
        &states.faces,
        &states.edges,
        &bodies.faces,
        &bodies.edges,
        &bodies.poses,
    ];
    let views = textures.map(|t| t.create_view(&Default::default()));
    let mut entries = vec![wgpu::BindGroupEntry {
        binding: 0,
        resource: frame.as_entire_binding(),
    }];
    entries.extend((1..).zip(&views).map(|(binding, v)| wgpu::BindGroupEntry {
        binding,
        resource: wgpu::BindingResource::TextureView(v),
    }));
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("datum viewport scene"),
        layout,
        entries: &entries,
    })
}

/// Fill a [`table`] from its first item on.
fn write_texels<T: Pod>(queue: &wgpu::Queue, texture: &wgpu::Texture, mut texels: Vec<T>) {
    if texels.is_empty() {
        return;
    }
    let width = STATE_WIDTH as usize;
    let height = rows(texels.len() as u32).min(texture.height());
    texels.resize(width * height as usize, T::zeroed());
    queue.write_texture(
        texture.as_image_copy(),
        bytemuck::cast_slice(&texels),
        wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(std::mem::size_of::<T>() as u32 * STATE_WIDTH),
            rows_per_image: None,
        },
        wgpu::Extent3d {
            width: STATE_WIDTH,
            height,
            depth_or_array_layers: 1,
        },
    );
}

fn targets(device: &wgpu::Device, layout: &wgpu::BindGroupLayout, size: [u32; 2]) -> Targets {
    let texture =
        |label, format, samples, usage| target(device, label, size, format, samples, usage);
    let none = wgpu::TextureUsages::empty();
    let read = wgpu::TextureUsages::TEXTURE_BINDING;
    let view = |t: wgpu::Texture| t.create_view(&Default::default());
    let color = view(texture("scene", COLOR, 1, read));
    let mask = view(texture("marks", COLOR, 1, read));
    let picture = texture("picture", COLOR, 1, read | wgpu::TextureUsages::COPY_SRC);
    let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("datum viewport compose"),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&color),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(&mask),
            },
        ],
    });
    Targets {
        size,
        color_msaa: view(texture("scene msaa", COLOR, SAMPLES, none)),
        color,
        depth: view(texture("depth", DEPTH, SAMPLES, none)),
        mask_msaa: view(texture("marks msaa", COLOR, SAMPLES, none)),
        mask,
        picture_view: picture.create_view(&Default::default()),
        picture,
        bind,
    }
}

fn flat_targets(device: &wgpu::Device, size: [u32; 2]) -> FlatTargets {
    let texture = |label, format, usage| target(device, label, size, format, 1, usage);
    let depth = texture("flat depth", DEPTH, wgpu::TextureUsages::empty());
    FlatTargets {
        size,
        picture: texture("flat picture", FLAT_COLOR, wgpu::TextureUsages::COPY_SRC),
        depth: depth.create_view(&Default::default()),
    }
}

/// A texture to draw into.
fn target(
    device: &wgpu::Device,
    label: &str,
    size: [u32; 2],
    format: wgpu::TextureFormat,
    samples: u32,
    usage: wgpu::TextureUsages,
) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d {
            width: size[0],
            height: size[1],
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: samples,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | usage,
        view_formats: &[],
    })
}

/// What one pipeline differs in from the others.
struct Kind<'a> {
    vertex: &'a str,
    fragment: &'a str,
    buffers: &'a [Option<wgpu::VertexBufferLayout<'a>>],
    strip: bool,
    format: wgpu::TextureFormat,
    blend: Option<wgpu::BlendState>,
    writes: wgpu::ColorWrites,
    depth: Option<wgpu::DepthStencilState>,
    samples: u32,
    layout: &'a wgpu::PipelineLayout,
}

fn pipeline(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    k: Kind<'_>,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(k.vertex),
        layout: Some(k.layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some(k.vertex),
            compilation_options: Default::default(),
            buffers: k.buffers,
        },
        primitive: wgpu::PrimitiveState {
            topology: if k.strip {
                wgpu::PrimitiveTopology::TriangleStrip
            } else {
                wgpu::PrimitiveTopology::TriangleList
            },
            ..Default::default()
        },
        depth_stencil: k.depth,
        multisample: wgpu::MultisampleState {
            count: k.samples,
            ..Default::default()
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some(k.fragment),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format: k.format,
                blend: k.blend,
                write_mask: k.writes,
            })],
        }),
        multiview_mask: None,
        cache: None,
    })
}

fn pipeline_layout(
    device: &wgpu::Device,
    label: &str,
    groups: &[Option<&wgpu::BindGroupLayout>],
) -> wgpu::PipelineLayout {
    device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some(label),
        bind_group_layouts: groups,
        immediate_size: 0,
    })
}

/// What happens to the stencil buffer on front and back faces, which of its bits are compared
/// and which are written.
struct Stencils([wgpu::StencilFaceState; 2], u32, u32);

impl Stencils {
    const KEEP: Stencils = Stencils([wgpu::StencilFaceState::IGNORE; 2], 0, 0);
}

fn depth(
    write: bool,
    compare: wgpu::CompareFunction,
    stencil: Stencils,
) -> Option<wgpu::DepthStencilState> {
    let Stencils([front, back], read_mask, write_mask) = stencil;
    Some(wgpu::DepthStencilState {
        format: DEPTH,
        depth_write_enabled: Some(write),
        depth_compare: Some(compare),
        stencil: wgpu::StencilState {
            front,
            back,
            read_mask,
            write_mask,
        },
        bias: wgpu::DepthBiasState::default(),
    })
}

/// `fragment` colours the caps of a picture in this `format` with so many `samples`.
fn cap_pipelines(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    layout: &wgpu::PipelineLayout,
    fragment: &str,
    format: wgpu::TextureFormat,
    samples: u32,
) -> CapPipelines {
    use wgpu::{CompareFunction as Compare, StencilOperation as Stencil};

    let state = |compare, depth_fail_op, pass_op| wgpu::StencilFaceState {
        compare,
        fail_op: Stencil::Keep,
        depth_fail_op,
        pass_op,
    };
    let always = |pass_op| state(Compare::Always, Stencil::Keep, pass_op);
    let step = |writes, depth| {
        let kind = Kind {
            vertex: "vs_cap",
            fragment,
            buffers: &CAP,
            strip: false,
            format,
            blend: None,
            writes,
            depth,
            samples,
            layout,
        };
        pipeline(device, shader, kind)
    };
    let uncoloured = |depth| step(wgpu::ColorWrites::empty(), depth);
    CapPipelines {
        flush: uncoloured(depth(
            false,
            Compare::Always,
            Stencils([always(Stencil::Zero); 2], 0, FREE),
        )),
        count: uncoloured(depth(
            false,
            Compare::Always,
            Stencils(
                [Stencil::IncrementWrap, Stencil::DecrementWrap].map(always),
                0,
                COUNT,
            ),
        )),
        // Where it is free and the count is not 0, so together more than `FREE`. Clears the count
        // for the next body, which is drawn over this one.
        fill: step(
            wgpu::ColorWrites::ALL,
            depth(
                false,
                Compare::Less,
                Stencils(
                    [state(Compare::Less, Stencil::Zero, Stencil::Zero); 2],
                    FREE | COUNT,
                    BARE | COUNT,
                ),
            ),
        ),
        // Not `BARE` any more. `FREE`, the reference for all of them, has not that bit.
        depth: uncoloured(depth(
            true,
            Compare::Less,
            Stencils(
                [state(Compare::Equal, Stencil::Keep, Stencil::Keep); 2],
                BARE,
                0,
            ),
        )),
    }
}

fn flat(device: &wgpu::Device, shader: &wgpu::ShaderModule, scene: &wgpu::BindGroupLayout) -> Flat {
    let layout = &pipeline_layout(device, "datum flat picture", &[Some(scene)]);
    Flat {
        faces: pipeline(
            device,
            shader,
            Kind {
                vertex: "vs_face",
                fragment: "fs_face_flat",
                buffers: &MESH,
                strip: false,
                format: FLAT_COLOR,
                blend: None,
                writes: wgpu::ColorWrites::ALL,
                depth: depth(true, wgpu::CompareFunction::Less, Stencils::KEEP),
                samples: 1,
                layout,
            },
        ),
        caps: cap_pipelines(device, shader, layout, "fs_cap_flat", FLAT_COLOR, 1),
        targets: None,
    }
}

fn pipelines(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    scene: &wgpu::BindGroupLayout,
    compose: &wgpu::BindGroupLayout,
) -> Pipelines {
    use wgpu::CompareFunction as Compare;

    let scene_only = pipeline_layout(device, "datum viewport scene", &[Some(scene)]);
    let both = pipeline_layout(
        device,
        "datum viewport compose",
        &[Some(scene), Some(compose)],
    );
    let pipeline = |k| pipeline(device, shader, k);
    let all = wgpu::ColorWrites::ALL;
    let over = Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING);
    let lines = |vertex, fragment, buffers, compare| {
        pipeline(Kind {
            vertex,
            fragment,
            buffers,
            strip: true,
            format: COLOR,
            blend: over,
            writes: all,
            depth: depth(false, compare, Stencils::KEEP),
            samples: SAMPLES,
            layout: &scene_only,
        })
    };
    let max = wgpu::BlendComponent {
        src_factor: wgpu::BlendFactor::One,
        dst_factor: wgpu::BlendFactor::One,
        operation: wgpu::BlendOperation::Max,
    };
    Pipelines {
        faces: pipeline(Kind {
            vertex: "vs_face",
            fragment: "fs_face",
            buffers: &MESH,
            strip: false,
            format: COLOR,
            blend: None,
            writes: all,
            depth: depth(true, Compare::Less, Stencils::KEEP),
            samples: SAMPLES,
            layout: &scene_only,
        }),
        caps: cap_pipelines(device, shader, &scene_only, "fs_cap", COLOR, SAMPLES),
        grid: pipeline(Kind {
            vertex: "vs_full",
            fragment: "fs_grid",
            buffers: &[],
            strip: false,
            format: COLOR,
            blend: over,
            writes: all,
            depth: depth(false, Compare::LessEqual, Stencils::KEEP),
            samples: SAMPLES,
            layout: &scene_only,
        }),
        edges: lines("vs_edge", "fs_line", &LINE, Compare::LessEqual),
        outline: lines("vs_outline", "fs_line", &LINE, Compare::LessEqual),
        silhouettes: lines("vs_silhouette", "fs_line", &CURVED, Compare::LessEqual),
        marked_behind: lines("vs_marked_edge", "fs_line_behind", &LINE, Compare::Always),
        marked: lines("vs_marked_edge", "fs_line", &LINE, Compare::LessEqual),
        mask: pipeline(Kind {
            vertex: "vs_mask",
            fragment: "fs_mask",
            buffers: &MESH,
            strip: false,
            format: COLOR,
            blend: Some(wgpu::BlendState {
                color: max,
                alpha: max,
            }),
            writes: all,
            depth: None,
            samples: SAMPLES,
            layout: &scene_only,
        }),
        compose: pipeline(Kind {
            vertex: "vs_full",
            fragment: "fs_compose",
            buffers: &[],
            strip: false,
            format: COLOR,
            blend: None,
            writes: all,
            depth: None,
            samples: 1,
            layout: &both,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_view_proto::{BBox, Edge, Face, Surface};

    /// What decides whether a line fades: the facets of a gear tooth (6 mm long, 0.3 mm wide)
    /// and a small bore must fade early, the edge of a plate never before the plate is tiny.
    #[test]
    fn the_room_around_an_edge_is_its_own_size_or_its_narrower_face() {
        let face = |area| Face {
            node: 0,
            exact: true,
            surface: Surface::Plane {
                origin: [0.0; 3],
                normal: [0.0, 0.0, 1.0],
            },
            area,
            centroid: [0.0; 3],
            bbox: BBox {
                min: [0.0; 3],
                max: [0.0; 3],
            },
        };
        let edge = |curve, length, faces: &[u32]| Edge {
            curve,
            length,
            points: 0,
            count: 2,
            faces: faces.into(),
            smooth: false,
        };
        let line = || Curve::Line {
            direction: [0.0, 0.0, 1.0],
        };
        let circle = Curve::Circle {
            center: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            radius: 1.0,
            full: true,
        };
        let pi = std::f64::consts::PI;
        let scene = Scene {
            // A facet, its neighbour, a plate, the wall of a bore 10 deep.
            faces: [1.8, 1.8, 5000.0, 20.0 * pi].map(face).into(),
            edges: vec![
                edge(line(), 6.0, &[0, 1]),
                edge(circle, 2.0 * pi, &[2, 3]),
                edge(line(), 100.0, &[2]),
            ],
            ..Scene::default()
        };
        let rooms = room_around_edges(&scene);
        let wanted = [0.3, 2.0, 50.0];
        assert!(
            rooms.iter().zip(wanted).all(|(r, w)| (r - w).abs() < 1e-5),
            "{rooms:?}"
        );
    }
}
