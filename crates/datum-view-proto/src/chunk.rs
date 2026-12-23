//! One body on its own, and how it is packed.
//!
//! A [`Shape`] says nothing about where the body stands, what it is called or which build it
//! is of: all that changes from one build to the next while the body does not, and is in the
//! scene's table ([`crate::codec`]). So its packed form, a CHUNK named by its content, stays
//! good for as long as the body itself.
//!
//! ```text
//! u32  length of what follows, unpacked; then packed with zstd:
//! u32x9 how many faces, edges, vertices, triangles, points of edges, of these on no vertex,
//!       faces of edges, numbers, bytes of names
//! u8   kind of each face, then of each edge · the names as JSON
//! u32  triangles · face of each triangle · points of each edge · faces of each edge, how many
//!      and which · the vertex each point of an edge lies on
//! f32  positions · normals · points of edges on no vertex
//! f64  the numbers of the faces, then of the edges · ends of the edges
//! ```
//!
//! Little-endian. A u32 is written as its difference to one before it, and of many the lowest
//! bytes come first, then the next ones; an f32 likewise as the difference of its bits, but in
//! one piece; an f64 as it is. Measured on 2026-12-23 with a machine of 231 bodies and 1.04 million
//! triangles, which was 99 MB as JSON and raw arrays:
//!
//! | packed with | size | packing | unpacking in a browser |
//! |---|---|---|---|
//! | LZ4, no differences | 27.5 MB | 0.1 s | 0.04 s |
//! | LZ4 | 15.9 MB | 0.1 s | 0.04 s |
//! | deflate, level 6 | 11.8 MB | 2.6 s | 0.1 to 0.2 s |
//! | zstd, level 3 | 10.6 MB | 0.2 s | 0.2 s |
//! | zstd, level 9 | 9.7 MB | 1.6 s | 0.3 s |
//!
//! At 50 Mbit/s a megabyte takes 0.16 s. Points of edges as numbers of vertices, which came after
//! that table, take another 1.2 MB off.

use std::fmt;

use serde::{Deserialize, Serialize};

use crate::{BBox, Curve, Edge, Mesh, ProtoError, Surface};

/// The name of a chunk: the first half of the SHA-256 of what is in it.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct ChunkId(pub [u8; 16]);

#[cfg(feature = "pack")]
impl ChunkId {
    /// The name of a chunk with this in it.
    fn of(raw: &[u8]) -> ChunkId {
        use sha2::Digest;
        let mut id = ChunkId::default();
        id.0.copy_from_slice(&sha2::Sha256::digest(raw)[..16]);
        id
    }

    /// What is in the chunk of this name; refused when that has another one. A browser cannot tell,
    /// so nothing may be sent to one that was not looked at like this.
    pub fn open(self, chunk: &[u8]) -> Result<Vec<u8>, ProtoError> {
        let raw = unpacked(chunk)?;
        let is = ChunkId::of(&raw);
        (is == self)
            .then_some(raw)
            .ok_or_else(|| wrong(format!("the chunk {self} holds what is {is}")))
    }
}

impl fmt::Display for ChunkId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.iter().try_for_each(|b| write!(f, "{b:02x}"))
    }
}

impl fmt::Debug for ChunkId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

impl std::str::FromStr for ChunkId {
    type Err = String;

    fn from_str(text: &str) -> Result<Self, String> {
        let digit = |b: &u8| char::from(*b).to_digit(16).map(|d| d as u8);
        let digits: Option<Vec<u8>> = text.as_bytes().iter().map(digit).collect();
        let bytes: Option<Vec<u8>> = digits.map(|d| {
            d.chunks(2)
                .map(|two| two[0] << 4 | two[two.len() - 1])
                .collect()
        });
        bytes
            .filter(|_| text.len() == 32)
            .and_then(|b| b.try_into().ok())
            .map(ChunkId)
            .ok_or_else(|| format!("`{text}` names no chunk"))
    }
}

impl Serialize for ChunkId {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.collect_str(self)
    }
}

impl<'de> Deserialize<'de> for ChunkId {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let text = <std::borrow::Cow<'de, str>>::deserialize(d)?;
        text.parse().map_err(serde::de::Error::custom)
    }
}

/// Where a body stands: `turn` · p + `shift`, for a point p of its [`Shape`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Placement {
    /// A rotation, by rows.
    pub turn: [[f64; 3]; 3],
    /// mm.
    pub shift: [f64; 3],
}

impl Default for Placement {
    fn default() -> Self {
        Placement::HERE
    }
}

impl Placement {
    /// Where the shape itself is.
    pub const HERE: Placement = Placement {
        turn: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        shift: [0.0; 3],
    };

    pub fn is_here(&self) -> bool {
        *self == Placement::HERE
    }

    pub fn direction(&self, d: [f64; 3]) -> [f64; 3] {
        self.turn.map(|r| r[0] * d[0] + r[1] * d[1] + r[2] * d[2])
    }

    /// Summed in the order the compiler's own transforms are, so that both give the same bits.
    pub fn point(&self, p: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|k| {
            let r = self.turn[k];
            self.shift[k] + r[0] * p[0] + r[1] * p[1] + r[2] * p[2]
        })
    }

    /// Whether every axis goes along an axis again. Then the smallest box around a thing turns
    /// with it; otherwise [`Self::bbox`] is larger than the smallest.
    pub fn keeps_boxes(&self) -> bool {
        self.turn
            .iter()
            .flatten()
            .all(|x| x.abs() == 1.0 || *x == 0.0)
    }

    /// A box around what `b` was a box of.
    pub fn bbox(&self, b: &BBox) -> BBox {
        let corner = |i: usize| -> [f64; 3] {
            self.point(std::array::from_fn(|k| [b.min, b.max][i >> k & 1][k]))
        };
        let first = corner(0);
        let grown = |[min, max]: [[f64; 3]; 2], p: [f64; 3]| {
            let lower = std::array::from_fn(|k| min[k].min(p[k]));
            [lower, std::array::from_fn(|k| max[k].max(p[k]))]
        };
        let [min, max] = (1..8).map(corner).fold([first, first], grown);
        BBox { min, max }
    }

    fn surface(&self, s: &Surface) -> Surface {
        let (point, direction) = (
            |p: &[f64; 3]| self.point(*p),
            |d: &[f64; 3]| self.direction(*d),
        );
        match s {
            Surface::Plane { origin, normal } => Surface::Plane {
                origin: point(origin),
                normal: direction(normal),
            },
            Surface::Cylinder {
                origin,
                axis,
                radius,
                internal,
            } => Surface::Cylinder {
                origin: point(origin),
                axis: direction(axis),
                radius: *radius,
                internal: *internal,
            },
            Surface::Cone {
                origin,
                axis,
                radius,
                half_angle_deg,
                internal,
            } => Surface::Cone {
                origin: point(origin),
                axis: direction(axis),
                radius: *radius,
                half_angle_deg: *half_angle_deg,
                internal: *internal,
            },
            Surface::Sphere {
                center,
                radius,
                internal,
            } => Surface::Sphere {
                center: point(center),
                radius: *radius,
                internal: *internal,
            },
            Surface::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => Surface::Torus {
                center: point(center),
                axis: direction(axis),
                major_radius: *major_radius,
                minor_radius: *minor_radius,
            },
            Surface::Other { name } => Surface::Other { name: name.clone() },
        }
    }

    fn curve(&self, c: &Curve) -> Curve {
        match c {
            Curve::Line { direction } => Curve::Line {
                direction: self.direction(*direction),
            },
            Curve::Circle {
                center,
                axis,
                radius,
                full,
            } => Curve::Circle {
                center: self.point(*center),
                axis: self.direction(*axis),
                radius: *radius,
                full: *full,
            },
            Curve::Other { name } => Curve::Other { name: name.clone() },
        }
    }
}

/// The geometry of one body, in a frame of its own. Faces, edges and vertices are counted from
/// its own first one, and the polylines of its edges follow one another.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shape {
    pub faces: Vec<FaceShape>,
    pub edges: Vec<Edge>,
    pub mesh: Mesh,
}

/// What a [`crate::Face`] is by itself, without the node that made it.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceShape {
    pub surface: Surface,
    /// mm².
    pub area: f64,
    pub centroid: [f64; 3],
    pub bbox: BBox,
}

impl Shape {
    /// The same body where `to` puts it. `boxes`: those of its faces there, where they are known
    /// better than the placement tells.
    pub(crate) fn placed(mut self, to: &Placement, boxes: &[BBox]) -> Shape {
        if to.is_here() {
            return self;
        }
        for (i, f) in self.faces.iter_mut().enumerate() {
            f.surface = to.surface(&f.surface);
            f.centroid = to.point(f.centroid);
            f.bbox = boxes.get(i).copied().unwrap_or_else(|| to.bbox(&f.bbox));
        }
        for e in &mut self.edges {
            e.curve = to.curve(&e.curve);
        }
        let m = &mut self.mesh;
        // In f64, rounded once.
        for p in m.positions.iter_mut().chain(&mut m.edge_points) {
            *p = to.point(p.map(f64::from)).map(|x| x as f32);
        }
        for n in &mut m.normals {
            *n = to.direction(n.map(f64::from)).map(|x| x as f32);
        }
        for (ends, e) in m.edge_ends.iter_mut().zip(&self.edges) {
            // An edge that is a point (the tip of a cone) has none, and 0 stands there.
            if !matches!(&e.curve, Curve::Other { name } if name == "point") {
                *ends = ends.map(|p| to.point(p));
            }
        }
        self
    }
}

/// More than this no chunk unpacks to: what claims to is refused before room is made for it.
const LARGEST: usize = 1 << 30;

/// Which edges and faces have which numbers, by kind.
mod kind {
    pub const PLANE: u8 = 0;
    pub const CYLINDER: u8 = 1;
    pub const CONE: u8 = 2;
    pub const SPHERE: u8 = 3;
    pub const TORUS: u8 = 4;
    pub const OTHER: u8 = 5;
    /// With one of those above.
    pub const INTERNAL: u8 = 0x80;

    pub const LINE: u8 = 0;
    pub const ARC: u8 = 1;
    pub const CIRCLE: u8 = 2;
    /// With one of those above, or `OTHER`.
    pub const SMOOTH: u8 = 0x80;
}

fn wrong(why: impl Into<String>) -> ProtoError {
    ProtoError::Decode(why.into())
}

// ---------------------------------------------------------------------------
// Packing: only where scenes are made
// ---------------------------------------------------------------------------

/// A packed chunk and its name.
#[cfg(feature = "pack")]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Packed {
    pub id: ChunkId,
    pub bytes: Vec<u8>,
}

#[cfg(feature = "pack")]
impl Packed {
    /// Equal content gives an equal chunk.
    pub fn new(raw: &[u8]) -> Result<Packed, ProtoError> {
        /// zstd's own choice. The next ones up to 9 take 7 times as long for 8 % less.
        const LEVEL: i32 = 3;
        let id = ChunkId::of(raw);
        let length = u32::try_from(raw.len())
            .ok()
            .filter(|n| *n as usize <= LARGEST);
        let length = length.ok_or_else(|| wrong("a body is too large to send"))?;
        let mut bytes = length.to_le_bytes().to_vec();
        let packed = zstd::bulk::compress(raw, LEVEL).map_err(|e| wrong(e.to_string()))?;
        bytes.extend_from_slice(&packed);
        Ok(Packed { id, bytes })
    }
}

#[cfg(feature = "pack")]
impl Shape {
    pub fn pack(&self) -> Result<Packed, ProtoError> {
        Packed::new(&self.raw()?)
    }

    /// The table at the top of this file, before zstd.
    fn raw(&self) -> Result<Vec<u8>, ProtoError> {
        let m = &self.mesh;
        let polylines: u64 = self.edges.iter().map(|e| u64::from(e.count)).sum();
        if m.normals.len() != m.positions.len()
            || m.triangle_face.len() != m.triangles.len()
            || m.edge_ends.len() != self.edges.len()
            || polylines != m.edge_points.len() as u64
        {
            return Err(wrong("the lists of a body do not belong together"));
        }
        let bits = |p: &[f32; 3]| p.map(f32::to_bits);
        // The polylines lie on the mesh: a point of one is a vertex, and its number packs better.
        let mut by_place: Vec<([u32; 3], u32)> = (m.positions.iter().map(bits)).zip(0..).collect();
        by_place.sort_unstable();
        let mut spare: Vec<[f32; 3]> = Vec::new();
        let on = m.edge_points.iter().map(|p| {
            let place = bits(p);
            match by_place.get(by_place.partition_point(|(at, _)| *at < place)) {
                Some((at, vertex)) if *at == place => *vertex,
                _ => {
                    spare.push(*p);
                    (m.positions.len() + spare.len() - 1) as u32
                }
            }
        });
        let on: Vec<u32> = on.collect();

        let (mut kinds, mut names, mut numbers) = (Vec::new(), Vec::new(), Vec::new());
        for f in &self.faces {
            kinds.push(face_numbers(f, &mut numbers, &mut names));
        }
        for e in &self.edges {
            kinds.push(edge_numbers(e, &mut numbers, &mut names));
        }
        let names = serde_json::to_vec(&names).map_err(|e| wrong(e.to_string()))?;
        let faces_of_edges: usize = self.edges.iter().map(|e| e.faces.len()).sum();

        let mut out = Vec::new();
        for n in [
            self.faces.len(),
            self.edges.len(),
            m.positions.len(),
            m.triangles.len(),
            m.edge_points.len(),
            spare.len(),
            faces_of_edges,
            numbers.len(),
            names.len(),
        ] {
            let n = u32::try_from(n).map_err(|_| wrong("a body has over 2^32 items"))?;
            out.extend_from_slice(&n.to_le_bytes());
        }
        out.extend_from_slice(&kinds);
        out.extend_from_slice(&names);
        put_words(&mut out, 1, m.triangles.iter().flatten().copied());
        put_words(&mut out, 1, m.triangle_face.iter().copied());
        put_words(&mut out, 1, self.edges.iter().map(|e| e.count));
        put_words(&mut out, 1, self.edges.iter().map(|e| e.faces.len() as u32));
        put_words(
            &mut out,
            2,
            self.edges.iter().flat_map(|e| &e.faces).copied(),
        );
        put_words(&mut out, 1, on.into_iter());
        for points in [&m.positions, &m.normals, &spare] {
            let bits: Vec<u32> = points.iter().flat_map(bits).collect();
            differences(&bits, 3).for_each(|d| out.extend_from_slice(&d.to_le_bytes()));
        }
        let ends = m.edge_ends.iter().flatten().flatten();
        for x in numbers.iter().chain(ends) {
            out.extend_from_slice(&x.to_le_bytes());
        }
        Ok(out)
    }
}

#[cfg(feature = "pack")]
fn face_numbers<'a>(f: &'a FaceShape, n: &mut Vec<f64>, names: &mut Vec<&'a str>) -> u8 {
    n.push(f.area);
    n.extend(f.centroid.iter().chain(&f.bbox.min).chain(&f.bbox.max));
    let side = |internal: bool| if internal { kind::INTERNAL } else { 0 };
    match &f.surface {
        Surface::Plane { origin, normal } => {
            n.extend(origin.iter().chain(normal));
            kind::PLANE
        }
        Surface::Cylinder {
            origin,
            axis,
            radius,
            internal,
        } => {
            n.extend(origin.iter().chain(axis).chain([radius]));
            kind::CYLINDER | side(*internal)
        }
        Surface::Cone {
            origin,
            axis,
            radius,
            half_angle_deg,
            internal,
        } => {
            n.extend(origin.iter().chain(axis).chain([radius, half_angle_deg]));
            kind::CONE | side(*internal)
        }
        Surface::Sphere {
            center,
            radius,
            internal,
        } => {
            n.extend(center.iter().chain([radius]));
            kind::SPHERE | side(*internal)
        }
        Surface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => {
            n.extend(
                center
                    .iter()
                    .chain(axis)
                    .chain([major_radius, minor_radius]),
            );
            kind::TORUS
        }
        Surface::Other { name } => {
            names.push(name);
            kind::OTHER
        }
    }
}

#[cfg(feature = "pack")]
fn edge_numbers<'a>(e: &'a Edge, n: &mut Vec<f64>, names: &mut Vec<&'a str>) -> u8 {
    n.push(e.length);
    let of = match &e.curve {
        Curve::Line { direction } => {
            n.extend(direction);
            kind::LINE
        }
        Curve::Circle {
            center,
            axis,
            radius,
            full,
        } => {
            n.extend(center.iter().chain(axis).chain([radius]));
            if *full {
                kind::CIRCLE
            } else {
                kind::ARC
            }
        }
        Curve::Other { name } => {
            names.push(name);
            kind::OTHER
        }
    };
    of | if e.smooth { kind::SMOOTH } else { 0 }
}

/// Each number less the one `back` before it, small ones of either sign as small numbers.
#[cfg(feature = "pack")]
fn differences(v: &[u32], back: usize) -> impl Iterator<Item = u32> + '_ {
    let before = std::iter::repeat_n(&0, back).chain(v);
    v.iter().zip(before).map(|(x, b)| {
        let d = x.wrapping_sub(*b) as i32;
        ((d << 1) ^ (d >> 31)) as u32
    })
}

#[cfg(feature = "pack")]
fn put_words(out: &mut Vec<u8>, back: usize, words: impl Iterator<Item = u32>) {
    let words: Vec<u32> = words.collect();
    let words: Vec<u32> = differences(&words, back).collect();
    for byte in 0..4 {
        out.extend(words.iter().map(|w| w.to_le_bytes()[byte]));
    }
}

// ---------------------------------------------------------------------------
// Unpacking
// ---------------------------------------------------------------------------

/// What a chunk holds, before anything of it is believed.
pub(crate) fn unpacked(chunk: &[u8]) -> Result<Vec<u8>, ProtoError> {
    let (length, packed) = chunk
        .split_first_chunk()
        .ok_or_else(|| wrong("truncated"))?;
    let length = u32::from_le_bytes(*length) as usize;
    let mut raw = Vec::new();
    if length > LARGEST || raw.try_reserve_exact(length).is_err() {
        return Err(wrong(format!("a chunk of {length} bytes")));
    }
    ruzstd::decoding::FrameDecoder::new()
        .decode_all_to_vec(packed, &mut raw)
        .map_err(|e| wrong(format!("a chunk cannot be unpacked: {e}")))?;
    if raw.len() != length {
        return Err(wrong("a chunk of another length"));
    }
    Ok(raw)
}

impl Shape {
    /// The body in a chunk.
    pub fn unpack(chunk: &[u8]) -> Result<Shape, ProtoError> {
        Shape::read(&unpacked(chunk)?)
    }

    /// The table at the top of this file, before zstd. Every index in it is checked, so nobody has
    /// to do it again.
    pub(crate) fn read(raw: &[u8]) -> Result<Shape, ProtoError> {
        let mut r = Reader(raw);
        let mut count = || {
            r.take(4)
                .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize)
        };
        let [nf, ne, nv, nt, np] = [count()?, count()?, count()?, count()?, count()?];
        let [spare, faces_of_edges, numbers, names] = [count()?, count()?, count()?, count()?];

        let face_kinds = r.take(nf)?;
        let edge_kinds = r.take(ne)?;
        let names: Vec<String> =
            serde_json::from_slice(r.take(names)?).map_err(|e| wrong(e.to_string()))?;
        let triangles = r.words(nt.checked_mul(3).ok_or_else(|| wrong("truncated"))?, 1)?;
        let triangle_face = r.words(nt, 1)?;
        let points_of = r.words(ne, 1)?;
        let how_many = r.words(ne, 1)?;
        let edge_faces = r.words(faces_of_edges, 2)?;
        let on = r.words(np, 1)?;
        let mut positions = r.points(nv)?;
        let normals = r.points(nv)?;
        let spare = r.points(spare)?;
        let mut numbers = Numbers {
            left: r.numbers(numbers)?.into_iter(),
            names: names.into_iter(),
        };
        let ends = r.numbers(ne.checked_mul(6).ok_or_else(|| wrong("truncated"))?)?;
        if !r.0.is_empty() {
            return Err(wrong(format!("{} bytes too many", r.0.len())));
        }

        let bad = |what: &str| Err(wrong(format!("{what} out of range")));
        if triangles.iter().any(|v| *v as usize >= nv) {
            return bad("a triangle's vertex");
        }
        if triangle_face.iter().any(|f| *f as usize >= nf) {
            return bad("a triangle's face");
        }
        if edge_faces.iter().any(|f| *f as usize >= nf) {
            return bad("an edge's face");
        }
        // Not in usize, which has 32 bits in the browser and would wrap.
        let sum = |v: &[u32]| v.iter().copied().map(u64::from).sum::<u64>();
        if sum(&points_of) != np as u64 {
            return bad("an edge's points");
        }
        if sum(&how_many) != faces_of_edges as u64 {
            return bad("an edge's faces");
        }
        positions.extend(spare);
        let place = |v: &u32| positions.get(*v as usize).copied();
        let Some(edge_points) = on.iter().map(place).collect() else {
            return bad("the vertex of an edge's point");
        };
        positions.truncate(nv);

        let faces = face_kinds
            .iter()
            .map(|k| numbers.face(*k))
            .collect::<Result<_, _>>()?;
        let mut edges = Vec::with_capacity(ne);
        let (mut points, mut faces_left) = (0, &edge_faces[..]);
        for ((k, count), n) in edge_kinds.iter().zip(points_of).zip(how_many) {
            let (curve, length) = numbers.curve(k & !kind::SMOOTH)?;
            // The sums were checked.
            let (mine, rest) = faces_left.split_at(n as usize);
            faces_left = rest;
            edges.push(Edge {
                curve,
                length,
                points,
                count,
                faces: mine.to_vec(),
                smooth: k & kind::SMOOTH != 0,
            });
            points += count;
        }
        if numbers.left.next().is_some() || numbers.names.next().is_some() {
            return Err(wrong("more numbers than faces and edges have"));
        }
        Ok(Shape {
            faces,
            edges,
            mesh: Mesh {
                positions,
                normals,
                triangles: triangles.as_chunks::<3>().0.to_vec(),
                triangle_face,
                edge_points,
                edge_ends: ends.as_chunks::<3>().0.as_chunks::<2>().0.to_vec(),
            },
        })
    }
}

/// The numbers and names of faces and edges, taken in order.
struct Numbers {
    left: std::vec::IntoIter<f64>,
    names: std::vec::IntoIter<String>,
}

impl Numbers {
    fn one(&mut self) -> Result<f64, ProtoError> {
        self.left.next().ok_or_else(|| wrong("a number is missing"))
    }

    fn three(&mut self) -> Result<[f64; 3], ProtoError> {
        Ok([self.one()?, self.one()?, self.one()?])
    }

    fn name(&mut self) -> Result<String, ProtoError> {
        self.names.next().ok_or_else(|| wrong("a name is missing"))
    }

    fn face(&mut self, k: u8) -> Result<FaceShape, ProtoError> {
        let area = self.one()?;
        let centroid = self.three()?;
        let bbox = BBox {
            min: self.three()?,
            max: self.three()?,
        };
        let internal = k & kind::INTERNAL != 0;
        let surface = match k & !kind::INTERNAL {
            kind::PLANE => Surface::Plane {
                origin: self.three()?,
                normal: self.three()?,
            },
            kind::CYLINDER => Surface::Cylinder {
                origin: self.three()?,
                axis: self.three()?,
                radius: self.one()?,
                internal,
            },
            kind::CONE => Surface::Cone {
                origin: self.three()?,
                axis: self.three()?,
                radius: self.one()?,
                half_angle_deg: self.one()?,
                internal,
            },
            kind::SPHERE => Surface::Sphere {
                center: self.three()?,
                radius: self.one()?,
                internal,
            },
            kind::TORUS => Surface::Torus {
                center: self.three()?,
                axis: self.three()?,
                major_radius: self.one()?,
                minor_radius: self.one()?,
            },
            kind::OTHER => Surface::Other { name: self.name()? },
            other => return Err(wrong(format!("a face of kind {other}"))),
        };
        Ok(FaceShape {
            surface,
            area,
            centroid,
            bbox,
        })
    }

    fn curve(&mut self, k: u8) -> Result<(Curve, f64), ProtoError> {
        let length = self.one()?;
        let curve = match k {
            kind::LINE => Curve::Line {
                direction: self.three()?,
            },
            kind::ARC | kind::CIRCLE => Curve::Circle {
                center: self.three()?,
                axis: self.three()?,
                radius: self.one()?,
                full: k == kind::CIRCLE,
            },
            kind::OTHER => Curve::Other { name: self.name()? },
            other => return Err(wrong(format!("an edge of kind {other}"))),
        };
        Ok((curve, length))
    }
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], ProtoError> {
        let (taken, rest) = self
            .0
            .split_at_checked(n)
            .ok_or_else(|| wrong("truncated"))?;
        self.0 = rest;
        Ok(taken)
    }

    fn many(&mut self, n: usize, size: usize) -> Result<&'a [u8], ProtoError> {
        self.take(n.checked_mul(size).ok_or_else(|| wrong("truncated"))?)
    }

    fn words(&mut self, n: usize, back: usize) -> Result<Vec<u32>, ProtoError> {
        let bytes = self.many(n, 4)?;
        let (a, rest) = bytes.split_at(n);
        let (b, rest) = rest.split_at(n);
        let (c, d) = rest.split_at(n);
        let words = a.iter().zip(b).zip(c).zip(d);
        let words = words.map(|(((a, b), c), d)| u32::from_le_bytes([*a, *b, *c, *d]));
        Ok(summed(words, n, back))
    }

    fn points(&mut self, n: usize) -> Result<Vec<[f32; 3]>, ProtoError> {
        let bytes = self.many(n, 12)?;
        let words = bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| u32::from_le_bytes(*b));
        let floats: Vec<f32> = summed(words, 3 * n, 3)
            .into_iter()
            .map(f32::from_bits)
            .collect();
        Ok(floats.as_chunks::<3>().0.to_vec())
    }

    fn numbers(&mut self, n: usize) -> Result<Vec<f64>, ProtoError> {
        let bytes = self.many(n, 8)?;
        Ok(bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|b| f64::from_le_bytes(*b))
            .collect())
    }
}

/// [`differences`] undone.
fn summed(words: impl Iterator<Item = u32>, n: usize, back: usize) -> Vec<u32> {
    let mut out: Vec<u32> = Vec::with_capacity(n);
    for (i, w) in words.enumerate() {
        let d = (w >> 1) ^ 0u32.wrapping_sub(w & 1);
        let before = if i < back { 0 } else { out[i - back] };
        out.push(before.wrapping_add(d));
    }
    out
}

#[cfg(all(test, feature = "pack"))]
mod tests {
    use super::*;

    /// A shape with every kind of surface and curve, and a point of an edge that is on no vertex.
    fn every_kind() -> Shape {
        let (p, q) = ([0.1, 1.0 / 3.0, -1e9], [0.0, 0.6, 0.8]);
        let surfaces = [
            Surface::Plane {
                origin: p,
                normal: q,
            },
            Surface::Cylinder {
                origin: p,
                axis: q,
                radius: 3.0,
                internal: true,
            },
            Surface::Cone {
                origin: p,
                axis: q,
                radius: 0.1 + 0.2,
                half_angle_deg: -15.0,
                internal: false,
            },
            Surface::Sphere {
                center: p,
                radius: 1e-300,
                internal: true,
            },
            Surface::Torus {
                center: p,
                axis: q,
                major_radius: 7.0,
                minor_radius: 1.0 / 7.0,
            },
            Surface::Other {
                name: "b-spline".into(),
            },
        ];
        let curves = [
            Curve::Line { direction: q },
            Curve::Circle {
                center: p,
                axis: q,
                radius: 2.0,
                full: true,
            },
            Curve::Circle {
                center: q,
                axis: p,
                radius: 2.5,
                full: false,
            },
            Curve::Other {
                name: "bezier".into(),
            },
        ];
        let vertices = [[0.0, -0.0, 1.5], [1e30, -1e-30, 2.0], [f32::MIN, 0.1, 3.0]];
        let faces = surfaces.into_iter().map(|surface| FaceShape {
            surface,
            area: 1.0 / 3.0,
            centroid: p,
            bbox: BBox { min: p, max: q },
        });
        let faces: Vec<_> = faces.collect();
        let edges = (0u32..).zip(curves).map(|(i, curve)| Edge {
            curve,
            length: f64::from(i),
            // The last one is a seam.
            points: 2 * i,
            count: if i < 3 { 2 } else { 0 },
            faces: (0..i).collect(),
            smooth: i % 2 == 1,
        });
        let edges: Vec<_> = edges.collect();
        Shape {
            mesh: Mesh {
                positions: vertices.to_vec(),
                normals: vec![[0.0, 0.6, 0.8], [1.0, 0.0, 0.0], [f32::NAN, 0.0, 0.0]],
                triangles: vec![[2, 0, 1], [1, 0, 2]],
                triangle_face: vec![5, 0],
                edge_points: [2, 0, 1, 1, 0, 2]
                    .map(|v| vertices[v])
                    .into_iter()
                    .enumerate()
                    .map(|(i, p)| if i == 3 { [9.0, 8.0, 7.0] } else { p })
                    .collect(),
                edge_ends: vec![[p, q]; edges.len()],
            },
            faces,
            edges,
        }
    }

    /// Bit for bit, as text also tells -0 from 0 and one NaN from none.
    // Value: protects=what the kernel measured arrives without a lost digit; fails_when=a number,
    // name or index changes on the way, or a chunk depends on more than what is in it.
    #[test]
    fn a_shape_comes_out_as_it_went_in() {
        let shape = every_kind();
        let packed = shape.pack().unwrap();
        assert_eq!(packed, shape.clone().pack().unwrap());
        let got = Shape::unpack(&packed.bytes).unwrap();
        assert_eq!(format!("{got:?}"), format!("{shape:?}"));
        let empty = Shape::default();
        assert_eq!(Shape::unpack(&empty.pack().unwrap().bytes).unwrap(), empty);
        let id = packed.id;
        assert_eq!(id.to_string().parse(), Ok(id));
        for no_name in ["", "00", &"g".repeat(32), &"0".repeat(33)] {
            assert!(no_name.parse::<ChunkId>().is_err());
        }
    }

    // Value: protects=the browser uses the indices of a chunk unchecked; fails_when=a chunk with a
    // wrong count or index is taken, or one brings the reader down.
    #[test]
    fn a_broken_chunk_is_refused_and_never_a_crash() {
        let raw = every_kind().raw().unwrap();
        let read = |raw: &[u8]| Shape::unpack(&Packed::new(raw).unwrap().bytes);
        assert!(read(&raw).is_ok());
        for n in 0..raw.len() {
            assert!(read(&raw[..n]).is_err(), "{n} bytes");
        }
        assert!(read(&[&raw[..], &[0]].concat()).is_err());
        // Every byte wrong once: refused, or a shape whose indices are all in range.
        for i in 0..raw.len() {
            for with in [0x01, 0x80, 0xff] {
                let mut raw = raw.clone();
                raw[i] ^= with;
                let Ok(s) = read(&raw) else { continue };
                let (nf, m) = (s.faces.len() as u32, &s.mesh);
                assert!(m
                    .triangles
                    .iter()
                    .flatten()
                    .all(|v| (*v as usize) < m.positions.len()));
                assert!(m.triangle_face.iter().all(|f| *f < nf));
                assert!(s.edges.iter().flat_map(|e| &e.faces).all(|f| *f < nf));
                let ends = s.edges.iter().map(|e| (e.points + e.count) as usize);
                assert!(ends.max() <= Some(m.edge_points.len()));
                assert_eq!(m.normals.len(), m.positions.len());
                assert_eq!(m.edge_ends.len(), s.edges.len());
            }
        }
        let packed = every_kind().pack().unwrap().bytes;
        for n in 0..packed.len() {
            assert!(Shape::unpack(&packed[..n]).is_err(), "{n} packed bytes");
        }
        // It claims to be larger, smaller, or larger than any memory.
        for length in [0, raw.len() as u32 - 1, raw.len() as u32 + 1, u32::MAX] {
            let claims = [&length.to_le_bytes()[..], &packed[4..]].concat();
            assert!(Shape::unpack(&claims).is_err(), "{length}");
        }
    }

    // Value: protects=no scene is written that nobody can read; fails_when=lists of different
    // length are packed.
    #[test]
    fn lists_that_do_not_belong_together_are_not_packed() {
        type Break = fn(&mut Shape);
        let broken: [Break; 4] = [
            |s| s.mesh.normals.truncate(1),
            |s| s.mesh.triangle_face.push(0),
            |s| s.mesh.edge_ends.clear(),
            |s| s.edges[0].count = 1,
        ];
        for break_it in broken {
            let mut shape = every_kind();
            break_it(&mut shape);
            assert!(shape.pack().is_err());
        }
    }

    // Value: protects=a turned body has the numbers the kernel would give it; fails_when=one of
    // them stays behind, or a box is turned as if its corners were enough.
    #[test]
    fn a_placement_moves_everything_about_a_body() {
        let quarter = Placement {
            turn: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            shift: [10.0, 0.0, 0.0],
        };
        assert!(quarter.keeps_boxes() && Placement::HERE.keeps_boxes());
        let b = BBox {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 2.0, 3.0],
        };
        let turned = quarter.bbox(&b);
        assert_eq!(
            (turned.min, turned.max),
            ([8.0, 0.0, 0.0], [10.0, 1.0, 3.0])
        );
        let (s, c) = (0.6, 0.8);
        let odd = Placement {
            turn: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
            shift: [0.0; 3],
        };
        assert!(!odd.keeps_boxes());
        let around = odd.bbox(&b);
        assert_eq!(
            (around.min, around.max),
            ([-1.2, 0.0, 0.0], [0.8, 2.2, 3.0])
        );

        let shape = Shape {
            faces: vec![FaceShape {
                surface: Surface::Cylinder {
                    origin: [1.0, 0.0, 0.0],
                    axis: [1.0, 0.0, 0.0],
                    radius: 2.0,
                    internal: true,
                },
                area: 5.0,
                centroid: [0.0, 1.0, 0.0],
                bbox: b,
            }],
            edges: vec![Edge {
                curve: Curve::Line {
                    direction: [1.0, 0.0, 0.0],
                },
                length: 1.0,
                points: 0,
                count: 2,
                faces: vec![0],
                smooth: false,
            }],
            mesh: Mesh {
                positions: vec![[1.0, 0.0, 0.0]],
                normals: vec![[1.0, 0.0, 0.0]],
                triangles: vec![],
                triangle_face: vec![],
                edge_points: vec![[1.0, 0.0, 0.0], [0.0; 3]],
                edge_ends: vec![[[1.0, 0.0, 0.0], [0.0; 3]]],
            },
        };
        let moved = shape.placed(&quarter, &[]);
        let face = &moved.faces[0];
        let Surface::Cylinder { origin, axis, .. } = face.surface else {
            panic!("{face:?}")
        };
        assert_eq!((origin, axis), ([10.0, 1.0, 0.0], [0.0, 1.0, 0.0]));
        assert_eq!(
            (face.area, face.centroid, face.bbox),
            (5.0, [9.0, 0.0, 0.0], turned)
        );
        let direction = [0.0, 1.0, 0.0];
        assert_eq!(moved.edges[0].curve, Curve::Line { direction });
        let m = &moved.mesh;
        assert_eq!(
            (m.positions[0], m.normals[0]),
            ([10.0, 1.0, 0.0], [0.0, 1.0, 0.0])
        );
        assert_eq!(m.edge_points, [[10.0, 1.0, 0.0], [10.0, 0.0, 0.0]]);
        assert_eq!(m.edge_ends, [[[10.0, 1.0, 0.0], [10.0, 0.0, 0.0]]]);
    }
}
