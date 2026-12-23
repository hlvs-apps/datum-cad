//! One build's geometry and what it was built from.
//!
//! Faces, edges and nodes are referred to by INDEX into their list, valid for one
//! generation only: ids shift when the source changes, so nothing keeps one across builds.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::Assembly;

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
}

/// A place in the source.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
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
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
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
