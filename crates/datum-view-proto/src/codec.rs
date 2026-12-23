//! The binary scene frame.
//!
//! ```text
//! u8   PROTO_VERSION
//! u32  header length, then the header: JSON { "scene": Scene, "counts": [..6] }
//! f32x3 positions · f32x3 normals · u32x3 triangles · u32 triangle_face · f32x3 edge_points
//! · f64x6 edge_ends
//! ```
//!
//! Little-endian throughout. The same bytes are the display build's output file.

use serde::{Deserialize, Serialize};

use crate::{Mesh, Scene, PROTO_VERSION};

/// Why a frame was refused.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ProtoError {
    /// The other end speaks another protocol version.
    Version { theirs: u8, ours: u8 },
    /// Not a frame of this protocol, with the reason.
    Decode(String),
}

impl std::fmt::Display for ProtoError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ProtoError::Version { theirs, ours } => {
                write!(f, "protocol version {theirs}, this side speaks {ours}")
            }
            ProtoError::Decode(why) => write!(f, "malformed frame: {why}"),
        }
    }
}

impl std::error::Error for ProtoError {}

#[derive(Serialize)]
struct HeaderOut<'a> {
    scene: &'a Scene,
    counts: [u32; 6],
}

#[derive(Deserialize)]
struct HeaderIn {
    scene: Scene,
    counts: [u32; 6],
}

/// Encode a scene. Deterministic: equal scenes give equal bytes.
pub fn encode_scene(scene: &Scene) -> Result<Vec<u8>, ProtoError> {
    let m = &scene.mesh;
    let count = |n: usize| {
        u32::try_from(n).map_err(|_| ProtoError::Decode("the mesh has over 2^32 items".into()))
    };
    let counts = [
        count(m.positions.len())?,
        count(m.normals.len())?,
        count(m.triangles.len())?,
        count(m.triangle_face.len())?,
        count(m.edge_points.len())?,
        count(m.edge_ends.len())?,
    ];
    let header = serde_json::to_vec(&HeaderOut { scene, counts })
        .map_err(|e| ProtoError::Decode(e.to_string()))?;
    let mut out = Vec::with_capacity(
        5 + header.len()
            + 12 * (m.positions.len() + m.normals.len() + m.triangles.len() + m.edge_points.len())
            + 4 * m.triangle_face.len()
            + 48 * m.edge_ends.len(),
    );
    out.push(PROTO_VERSION);
    out.extend_from_slice(&count(header.len())?.to_le_bytes());
    out.extend_from_slice(&header);
    let floats = |out: &mut Vec<u8>, v: &[[f32; 3]]| {
        for x in v.iter().flatten() {
            out.extend_from_slice(&x.to_le_bytes());
        }
    };
    floats(&mut out, &m.positions);
    floats(&mut out, &m.normals);
    for x in m.triangles.iter().flatten() {
        out.extend_from_slice(&x.to_le_bytes());
    }
    for x in &m.triangle_face {
        out.extend_from_slice(&x.to_le_bytes());
    }
    floats(&mut out, &m.edge_points);
    for x in m.edge_ends.iter().flatten().flatten() {
        out.extend_from_slice(&x.to_le_bytes());
    }
    Ok(out)
}

/// Decode a scene frame and check every index in it, so a viewer can use them unchecked.
pub fn decode_scene(bytes: &[u8]) -> Result<Scene, ProtoError> {
    let (&version, rest) = bytes
        .split_first()
        .ok_or_else(|| ProtoError::Decode("empty".into()))?;
    if version != PROTO_VERSION {
        return Err(ProtoError::Version {
            theirs: version,
            ours: PROTO_VERSION,
        });
    }
    let mut r = Reader(rest);
    let header_len = u32::from_le_bytes(r.array()?) as usize;
    let header: HeaderIn = serde_json::from_slice(r.take(header_len)?)
        .map_err(|e| ProtoError::Decode(e.to_string()))?;
    let [np, nn, nt, nf, ne, nx] = header.counts.map(|c| c as usize);
    let mut scene = header.scene;
    scene.mesh = Mesh {
        positions: r.triples(np, f32::from_le_bytes)?,
        normals: r.triples(nn, f32::from_le_bytes)?,
        triangles: r.triples(nt, u32::from_le_bytes)?,
        triangle_face: r.words(nf, u32::from_le_bytes)?,
        edge_points: r.triples(ne, f32::from_le_bytes)?,
        edge_ends: r.ends(nx)?,
    };
    if !r.0.is_empty() {
        return Err(ProtoError::Decode(format!("{} bytes too many", r.0.len())));
    }
    check(&scene)?;
    Ok(scene)
}

/// Refuses a value that does not fit the rest.
pub(crate) fn bad(what: &str) -> Result<(), ProtoError> {
    Err(ProtoError::Decode(format!("{what} out of range")))
}

fn check(s: &Scene) -> Result<(), ProtoError> {
    let m = &s.mesh;
    if m.normals.len() != m.positions.len() {
        return bad("the number of normals");
    }
    if m.triangle_face.len() != m.triangles.len() {
        return bad("the number of triangle faces");
    }
    if m.triangles
        .iter()
        .flatten()
        .any(|v| *v as usize >= m.positions.len())
    {
        return bad("a triangle's vertex");
    }
    if m.triangle_face.iter().any(|f| *f as usize >= s.faces.len()) {
        return bad("a triangle's face");
    }
    if s.faces.iter().any(|f| f.node as usize >= s.nodes.len()) {
        return bad("a face's node");
    }
    if s.nodes
        .iter()
        .enumerate()
        .any(|(i, n)| n.parent.is_some_and(|p| p as usize >= i))
    {
        return bad("a node's parent");
    }
    if s.edges.iter().any(|e| {
        // Not in usize, which has 32 bits in the browser and would wrap.
        u64::from(e.points) + u64::from(e.count) > m.edge_points.len() as u64
            || e.faces.iter().any(|f| *f as usize >= s.faces.len())
    }) {
        return bad("an edge's points or faces");
    }
    if m.edge_ends.len() != s.edges.len() {
        return bad("the number of edge ends");
    }
    s.assemblies.iter().try_for_each(|a| a.check(s.nodes.len()))
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], ProtoError> {
        if n > self.0.len() {
            return Err(ProtoError::Decode("truncated".into()));
        }
        let (a, b) = self.0.split_at(n);
        self.0 = b;
        Ok(a)
    }

    fn array(&mut self) -> Result<[u8; 4], ProtoError> {
        let b = self.take(4)?;
        Ok([b[0], b[1], b[2], b[3]])
    }

    fn words<T>(&mut self, n: usize, f: fn([u8; 4]) -> T) -> Result<Vec<T>, ProtoError> {
        let len = n
            .checked_mul(4)
            .ok_or_else(|| ProtoError::Decode("truncated".into()))?;
        Ok(self
            .take(len)?
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f(*b))
            .collect())
    }

    fn ends(&mut self, n: usize) -> Result<Vec<[[f64; 3]; 2]>, ProtoError> {
        let len = n
            .checked_mul(48)
            .ok_or_else(|| ProtoError::Decode("truncated".into()))?;
        let numbers: Vec<f64> = (self.take(len)?.as_chunks::<8>().0.iter())
            .map(|b| f64::from_le_bytes(*b))
            .collect();
        let points = numbers.as_chunks::<3>().0;
        Ok(points.as_chunks::<2>().0.to_vec())
    }

    fn triples<T: Copy>(
        &mut self,
        n: usize,
        f: fn([u8; 4]) -> T,
    ) -> Result<Vec<[T; 3]>, ProtoError> {
        let len = n
            .checked_mul(3)
            .ok_or_else(|| ProtoError::Decode("truncated".into()))?;
        Ok(self.words(len, f)?.as_chunks::<3>().0.to_vec())
    }
}
