//! One build's geometry and what it was built from.
//!
//! Faces, edges and nodes are referred to by INDEX into their list, valid for one
//! generation only: ids shift when the source changes, so nothing keeps one across builds.

use std::collections::BTreeMap;
use std::ops::Range;

use serde::{Deserialize, Serialize};

use crate::{Assembly, ChunkId, FaceShape, Placement, ProtoError, Shape};

/// One successful display build.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    /// Counts builds of this session; the server sets it.
    pub generation: u64,
    /// What is shown, for the title (`kopf_assembly.datum`).
    pub title: String,
    /// The construction trees, parents before children.
    pub nodes: Vec<Node>,
    pub faces: Vec<Face>,
    pub edges: Vec<Edge>,
    /// What can be taken apart; a design of single parts has none.
    pub assemblies: Vec<Assembly>,
    #[serde(skip)]
    pub mesh: Mesh,
    /// The bodies, one after another: together they are all of the lists above but the nodes.
    /// Empty where nobody cut the scene into bodies; then it is sent as one.
    #[serde(skip)]
    pub bodies: Vec<Body>,
}

/// One body: a run of each of the scene's lists.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Body {
    /// The part it is.
    pub node: u32,
    /// The name of its geometry. Two bodies of the same name in the same place are equal but
    /// for their nodes, also in two builds.
    pub chunk: ChunkId,
    pub placement: Placement,
    pub faces: Range<u32>,
    pub edges: Range<u32>,
    /// In [`Mesh::positions`] and [`Mesh::normals`].
    pub vertices: Range<u32>,
    pub triangles: Range<u32>,
    /// In [`Mesh::edge_points`].
    pub points: Range<u32>,
}

/// What a scene says of a body besides its [`Shape`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Placed {
    pub chunk: ChunkId,
    /// [`Body::node`].
    pub node: u32,
    #[serde(default, skip_serializing_if = "Placement::is_here")]
    pub placement: Placement,
    /// The nodes of its faces, in runs.
    pub faces: Vec<FaceRun>,
    /// The boxes of its faces, where the placement does not [keep](Placement::keeps_boxes) those
    /// of the shape; else empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub boxes: Vec<BBox>,
}

/// So many faces in a row with this [`Face::node`] and [`Face::exact`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FaceRun(pub u32, pub bool, pub u32);

impl FaceRun {
    pub fn of(faces: impl IntoIterator<Item = (u32, bool)>) -> Vec<FaceRun> {
        let mut runs: Vec<FaceRun> = Vec::new();
        for (node, exact) in faces {
            match runs.last_mut() {
                Some(FaceRun(n, e, count)) if (*n, *e) == (node, exact) => *count += 1,
                _ => runs.push(FaceRun(node, exact, 1)),
            }
        }
        runs
    }
}

/// A place in the source.
#[derive(Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct SourceRef {
    /// The file as the user would type it (relative to the opened design's folder where
    /// possible).
    pub file: String,
    /// 1-based.
    pub line: u32,
    /// 1-based, in characters.
    pub column: u32,
    pub end_line: u32,
    pub end_column: u32,
    /// The source text of the span, shortened to one readable line.
    pub excerpt: String,
}

/// Whether a node of this [`Node::kind`] is a body read from a file (a STEP or STL). datum did
/// not build it, so no source line belongs to one of its faces, only to the whole body.
pub fn read_from_file(kind: &str) -> bool {
    matches!(kind, "import_geometry" | "import_assembly")
}

/// What a node stands for in the pick hierarchy.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum NodeRole {
    /// An assembly or a union of separate parts.
    Group,
    /// One part: a body of its own, with a name, that can be hidden and coloured.
    Part,
    /// A construction step inside a part: a boolean, its operand, a fillet, a bore.
    Feature,
}

/// One node of the construction tree AS PLACED: a part assembled twice, or a bore in a
/// pattern of four, has one node per occurrence.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Node {
    /// Index of the node above; always smaller than this node's own. `None` for a root.
    pub parent: Option<u32>,
    pub role: NodeRole,
    /// What to call it: the part's registered or member name, the binding or function the
    /// source gives it (`bore_hole`), else the builder (`cylinder`).
    pub name: String,
    /// The builder, in source spelling (`cut`, `cylinder`, `bore_hole`).
    pub kind: String,
    /// The builder call: for a purchased part the call that names it (`cap_screw(M8, 40)`),
    /// for a spring the call that mounts it. `None` where no source text stands for it.
    pub source: Option<SourceRef>,
    /// The calls and loop passes that led to it, outermost first.
    pub chain: Vec<ChainStep>,
    /// Which copy this is under a pattern or mirror, from 0.
    pub copy: Option<u32>,
    /// Box of all faces below this node, mm; `None` when none of its faces survived.
    pub bbox: Option<BBox>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl BBox {
    /// The smallest box around both.
    pub fn joined(self, other: BBox) -> BBox {
        BBox {
            min: std::array::from_fn(|k| self.min[k].min(other.min[k])),
            max: std::array::from_fn(|k| self.max[k].max(other.max[k])),
        }
    }
}

/// One step of a node's build chain.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(tag = "step", rename_all = "snake_case")]
pub enum ChainStep {
    /// `function` was called at `at`.
    Call { function: String, at: SourceRef },
    /// Pass `pass` (from 0) of the loop at `at`, where `var` was `value`.
    Loop {
        var: String,
        pass: u64,
        value: Option<String>,
        at: SourceRef,
    },
}

/// One face of the built geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Face {
    /// The deepest node that made this face's surface.
    pub node: u32,
    /// `false`: an operation without face history stands between, so `node` is that
    /// operation and the viewer says "approximate".
    pub exact: bool,
    pub surface: Surface,
    /// mm².
    pub area: f64,
    pub centroid: [f64; 3],
    pub bbox: BBox,
}

/// The exact surface of a face.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Surface {
    /// `normal` points out of the material.
    Plane {
        origin: [f64; 3],
        normal: [f64; 3],
    },
    /// `internal`: a bore wall.
    Cylinder {
        origin: [f64; 3],
        axis: [f64; 3],
        radius: f64,
        internal: bool,
    },
    Cone {
        origin: [f64; 3],
        axis: [f64; 3],
        radius: f64,
        /// Negative where the cone narrows along `axis`. People are told it without the sign.
        half_angle_deg: f64,
        internal: bool,
    },
    Sphere {
        center: [f64; 3],
        radius: f64,
        internal: bool,
    },
    Torus {
        center: [f64; 3],
        axis: [f64; 3],
        major_radius: f64,
        minor_radius: f64,
    },
    Other {
        name: String,
    },
}

/// One edge of the built geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Edge {
    pub curve: Curve,
    /// mm.
    pub length: f64,
    /// Its polyline: `points .. points + count` in [`Mesh::edge_points`]. `count` is 0 for
    /// a seam, which is not drawn.
    pub points: u32,
    pub count: u32,
    /// The faces that meet here.
    pub faces: Vec<u32>,
    /// A tangent border (of a fillet): drawn lighter.
    pub smooth: bool,
}

/// The exact curve of an edge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Curve {
    Line {
        direction: [f64; 3],
    },
    Circle {
        center: [f64; 3],
        axis: [f64; 3],
        radius: f64,
        full: bool,
    },
    Other {
        name: String,
    },
}

/// The triangles and edge polylines, in mm. Sent as raw arrays after the JSON header of a
/// scene frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    /// Vertices; never shared between faces.
    pub positions: Vec<[f32; 3]>,
    /// Unit outward normal per vertex.
    pub normals: Vec<[f32; 3]>,
    /// Counter-clockwise seen from outside.
    pub triangles: Vec<[u32; 3]>,
    /// The [`Face`] of each triangle.
    pub triangle_face: Vec<u32>,
    /// All edge polylines, one after another ([`Edge::points`]).
    pub edge_points: Vec<[f32; 3]>,
    /// Where the curve of each [`Edge`] begins and ends, exactly: what one measures from. An
    /// arc runs counter-clockwise about its axis from the first to the second.
    pub edge_ends: Vec<[[f64; 3]; 2]>,
}

impl Scene {
    /// Put a body behind the others: the one place where a scene gets its geometry, on every side
    /// of every connection, so that it is the same everywhere.
    pub fn add(&mut self, shape: Shape, placed: &Placed) -> Result<(), ProtoError> {
        let boxes = match placed.placement.keeps_boxes() {
            true => 0,
            false => shape.faces.len(),
        };
        if placed.boxes.len() != boxes {
            let why = "the number of a body's boxes out of range";
            return Err(ProtoError::Decode(why.into()));
        }
        let shape = shape.placed(&placed.placement, &placed.boxes);
        self.append(shape, placed)
    }

    /// The same with a body of the build before that has not changed: as [`Scene::add`] of its
    /// shape, which need not be unpacked for that.
    pub(crate) fn take_over(
        &mut self,
        from: &Scene,
        body: &Body,
        placed: &Placed,
    ) -> Result<(), ProtoError> {
        self.append(from.cut_out(body), placed)
    }

    /// `shape` is where the scene has it.
    fn append(&mut self, shape: Shape, placed: &Placed) -> Result<(), ProtoError> {
        let faces = placed.faces.iter().map(|r| u64::from(r.2)).sum::<u64>();
        if faces != shape.faces.len() as u64 {
            let why = "a body has more or fewer faces than nodes for them";
            return Err(ProtoError::Decode(why.into()));
        }
        let end = |n: usize| {
            u32::try_from(n).map_err(|_| {
                ProtoError::Decode("the design has more than the viewer can count".into())
            })
        };
        let (m, new) = (&mut self.mesh, shape.mesh);
        let first = Body {
            node: placed.node,
            chunk: placed.chunk,
            placement: placed.placement,
            faces: end(self.faces.len())?..end(self.faces.len() + shape.faces.len())?,
            edges: end(self.edges.len())?..end(self.edges.len() + shape.edges.len())?,
            vertices: end(m.positions.len())?..end(m.positions.len() + new.positions.len())?,
            triangles: end(m.triangles.len())?..end(m.triangles.len() + new.triangles.len())?,
            points: end(m.edge_points.len())?..end(m.edge_points.len() + new.edge_points.len())?,
        };
        let nodes = placed.faces.iter();
        let nodes = nodes.flat_map(|r| std::iter::repeat_n((r.0, r.1), r.2 as usize));
        let faces = shape.faces.into_iter().zip(nodes);
        self.faces.extend(faces.map(|(f, (node, exact))| Face {
            node,
            exact,
            surface: f.surface,
            area: f.area,
            centroid: f.centroid,
            bbox: f.bbox,
        }));
        let (face, vertex, point) = (first.faces.start, first.vertices.start, first.points.start);
        self.edges.extend(shape.edges.into_iter().map(|mut e| {
            e.points += point;
            e.faces.iter_mut().for_each(|f| *f += face);
            e
        }));
        m.positions.extend(new.positions);
        m.normals.extend(new.normals);
        let triangles = new.triangles.iter().map(|t| t.map(|v| v + vertex));
        m.triangles.extend(triangles);
        m.triangle_face
            .extend(new.triangle_face.iter().map(|f| f + face));
        m.edge_points.extend(new.edge_points);
        m.edge_ends.extend(new.edge_ends);
        self.bodies.push(first);
        Ok(())
    }

    /// The part of the scene that is `body`, where it is there. Its runs must be of this scene.
    pub(crate) fn cut_out(&self, body: &Body) -> Shape {
        fn run<'a, T>(list: &'a [T], r: &Range<u32>) -> &'a [T] {
            list.get(r.start as usize..r.end as usize).unwrap_or(&[])
        }
        let m = &self.mesh;
        let mut edge_points = Vec::with_capacity(body.points.len());
        let edges = run(&self.edges, &body.edges).iter().map(|e| {
            let points = edge_points.len() as u32;
            let all = e.points..e.points.saturating_add(e.count);
            edge_points.extend_from_slice(run(&m.edge_points, &all));
            Edge {
                points,
                count: edge_points.len() as u32 - points,
                faces: e
                    .faces
                    .iter()
                    .map(|f| f.wrapping_sub(body.faces.start))
                    .collect(),
                ..e.clone()
            }
        });
        let edges = edges.collect();
        let of_vertex = |t: &[u32; 3]| t.map(|v| v.wrapping_sub(body.vertices.start));
        let of_face = |f: &u32| f.wrapping_sub(body.faces.start);
        Shape {
            faces: run(&self.faces, &body.faces)
                .iter()
                .map(|f| FaceShape {
                    surface: f.surface.clone(),
                    area: f.area,
                    centroid: f.centroid,
                    bbox: f.bbox,
                })
                .collect(),
            edges,
            mesh: Mesh {
                positions: run(&m.positions, &body.vertices).to_vec(),
                normals: run(&m.normals, &body.vertices).to_vec(),
                triangles: run(&m.triangles, &body.triangles)
                    .iter()
                    .map(of_vertex)
                    .collect(),
                triangle_face: run(&m.triangle_face, &body.triangles)
                    .iter()
                    .map(of_face)
                    .collect(),
                edge_points,
                edge_ends: run(&m.edge_ends, &body.edges).to_vec(),
            },
        }
    }

    /// A name for every node that means the same thing in the next build, where its index may
    /// be another: the names down to it, counting equal ones.
    pub fn keys(&self) -> Vec<String> {
        let mut seen: BTreeMap<String, u32> = BTreeMap::new();
        let mut out: Vec<String> = Vec::with_capacity(self.nodes.len());
        for n in &self.nodes {
            let above = n
                .parent
                .and_then(|p| out.get(p as usize))
                .map_or("", |s| s.as_str());
            let name = format!("{above}/{}", n.name);
            let nth = seen.entry(name.clone()).or_default();
            out.push(format!("{name}#{nth}"));
            *nth += 1;
        }
        out
    }

    /// The chain of nodes from the root down to `node`, itself included; what a breadcrumb
    /// shows. Empty for an index out of range.
    pub fn path(&self, node: u32) -> Vec<u32> {
        let mut path = Vec::new();
        let mut at = Some(node);
        while let Some(i) = at {
            let Some(n) = self.nodes.get(i as usize) else {
                break;
            };
            path.push(i);
            // Parents come first, so a malformed parent can never loop.
            at = n.parent.filter(|p| *p < i);
        }
        path.reverse();
        path
    }

    /// How many faces have no exact origin, as (of bodies read from a file, of bodies an
    /// operation without face history made).
    pub fn vague_faces(&self) -> (u64, u64) {
        let vague = self.faces.iter().filter(|f| !f.exact);
        let of_file = |f: &&Face| {
            let node = self.nodes.get(f.node as usize);
            node.is_some_and(|n| read_from_file(&n.kind))
        };
        let (read, rest): (Vec<&Face>, Vec<&Face>) = vague.partition(of_file);
        (read.len() as u64, rest.len() as u64)
    }

    /// The part `node` belongs to (itself when it is one).
    pub fn part_of(&self, node: u32) -> Option<u32> {
        self.path(node)
            .into_iter()
            .rev()
            .find(|i| self.nodes[*i as usize].role == NodeRole::Part)
    }

    /// Whether `node` is `above` or lies below it.
    pub fn is_below(&self, node: u32, above: u32) -> bool {
        self.path(node).contains(&above)
    }
}
