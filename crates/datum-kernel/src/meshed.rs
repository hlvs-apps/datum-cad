//! The faces of a shape that has its triangles: how far those are from the surface, finer ones where that is too far,
//! and what is missing where a face has none.
//!
//! The mesher of the kernel splits triangles that are off by too much only so often, leaves one with a side on a finely
//! divided edge as it is, and does not mind a face without triangles. Here what comes out is measured.

use std::collections::{BTreeMap, HashSet};

use occt_geom::{GeomSurface, HSurface};
use occt_gp::{Pnt, Pnt2d, XYZ};
use occt_mesh::{IncrementalMesh, Parameters};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::poly::{HTriangulation, Triangulation};
use occt_topo::top_exp::{map_shapes, map_shapes_and_unique_ancestors};
use occt_topo::top_tools::IndexedDataMapOfShapeListOfShape;
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Location, Orientation, Shape, ShapeEnum};

use crate::error::{fail, Answer};
use crate::integral::area_integral;

/// No face gets more triangles than so many by splitting them.
const MANY_TRIANGLES: usize = 1_500_000;

/// What the mesher is asked for when triangles are to lie within `deflection` (mm) of the surface. It follows this on the
/// edges; the triangles between them it can leave farther off.
pub(crate) fn asked(deflection: f64) -> Parameters {
    let mut out = Parameters {
        deflection,
        deflection_interior: deflection,
        angle: 0.5,
        angle_interior: 0.5,
        // Splits what is off on every kind of surface, not on splines alone.
        control_surface_deflection: true,
        enable_control_surface_deflection_all_surfaces: true,
        // Not coarser where an edge has a large tolerance.
        force_face_deflection: true,
        ..Parameters::default()
    };
    out.init();
    out
}

pub(crate) fn mesh(s: &Shape, deflection: f64) -> Answer<()> {
    IncrementalMesh::perform(s, asked(deflection))?;
    Ok(())
}

/// The same with fewer triangles, for collisions: what is off by too much is split afterwards, where it is.
pub(crate) fn mesh_coarsely(s: &Shape, deflection: f64) -> Answer<()> {
    let given = Parameters {
        deflection,
        angle: 0.5,
        ..Parameters::default()
    };
    IncrementalMesh::perform(s, given)?;
    Ok(())
}

/// A face with its triangles, both in the frame of the face itself.
pub(crate) struct MeshedFace {
    pub face: Face,
    pub surface: Option<HSurface>,
    pub mesh: HTriangulation,
    /// The sides of triangles that lie on an edge, sorted, where the edges themselves do not tell.
    pub on_edges: Option<Vec<Side>>,
}

impl MeshedFace {
    /// Nothing for a face without triangles.
    pub(crate) fn of(face: &Shape) -> Answer<Option<MeshedFace>> {
        let face = Face::from_shape_unchecked(face.located(Location::default()));
        let Some(mesh) = tool::triangulation(&face).0 else {
            return Ok(None);
        };
        if mesh.read().triangles.is_empty() {
            return Ok(None);
        }
        let surface = tool::surface_transformed(&face)?;
        Ok(Some(MeshedFace {
            face,
            surface,
            mesh,
            on_edges: None,
        }))
    }

    /// The faces of `s`, each once where several places of `s` have the same one.
    pub(crate) fn all(s: &Shape) -> Answer<Vec<MeshedFace>> {
        let mut seen = HashSet::new();
        let mut out = Vec::new();
        for face in Explorer::find(s, ShapeEnum::Face) {
            work::tick();
            if let Some(face) = MeshedFace::of(&face)? {
                if seen.insert(face.mesh.addr()) {
                    out.push(face);
                }
            }
        }
        Ok(out)
    }

    /// How far (mm) the surface is from the plane of each triangle: the farthest of its points over the middle of the
    /// triangle and over the middles of the sides. 0 where the face has no surface.
    pub(crate) fn strayed(&self) -> Answer<Vec<f64>> {
        let mesh = self.mesh.read();
        let surface = match &self.surface {
            Some(surface) if mesh.has_uv_nodes() => surface,
            _ => return Ok(vec![0.0; mesh.triangles.len()]),
        };
        let mut out = Vec::with_capacity(mesh.triangles.len());
        for t in &mesh.triangles {
            work::tick();
            let [a, b, c] = t.map(|n| mesh.nodes[n - 1].xyz());
            let normal = (b - a).crossed(c - a);
            let size = normal.modulus();
            let mut worst = 0.0_f64;
            // (A triangle without area has no plane, and nothing that could be off.)
            if size > 1e-300 {
                let [p, q, r] = t.map(|n| mesh.uv_nodes[n - 1]);
                let middle = ((p.x() + q.x() + r.x()) / 3.0, (p.y() + q.y() + r.y()) / 3.0);
                for (u, v) in [middle, halfway(p, q), halfway(q, r), halfway(r, p)] {
                    let off = ((surface.d0(u, v)?.xyz() - a).dot(normal) / size).abs();
                    if !off.is_finite() {
                        fail!("the surface has a point that is no number");
                    }
                    worst = worst.max(off);
                }
            }
            out.push(worst);
        }
        Ok(out)
    }

    /// Splits triangles until all are within `limit` (mm) as `strayed` measures them. How far the worst is off then.
    pub(crate) fn split_to(&self, limit: f64) -> Answer<f64> {
        for pass in 0.. {
            work::tick();
            let strayed = self.strayed()?;
            let worst = strayed.iter().copied().fold(0.0, f64::max);
            let bad: Vec<usize> = (0..strayed.len()).filter(|&t| strayed[t] > limit).collect();
            if bad.is_empty() || pass >= 6 || !self.split(&bad)? {
                return Ok(worst);
            }
        }
        unreachable!("the loop has no end of its own")
    }

    /// Splits the sides of the triangles `bad` in the middle of their parameters, with the triangles beyond them. The
    /// lines of the edges stay as they are, for the face on the other side has the same. False where all sides are such.
    pub(crate) fn split(&self, bad: &[usize]) -> Answer<bool> {
        let edges = self.lines_of_edges();
        let mut mesh = self.mesh.write();
        let (Some(surface), true) = (&self.surface, mesh.has_uv_nodes()) else {
            return Ok(false);
        };
        if mesh.triangles.len() > MANY_TRIANGLES {
            return Ok(false);
        }
        let mut sides: Vec<Side> = bad
            .iter()
            .flat_map(|&t| sides_of(mesh.triangles[t]))
            .collect();
        sides.sort_unstable();
        sides.dedup();
        let mut uses = vec![0; sides.len()];
        for side in mesh.triangles.iter().flat_map(|&t| sides_of(t)) {
            work::tick();
            if let Ok(k) = sides.binary_search(&side) {
                uses[k] += 1;
            }
        }
        // By side the node in its middle; 0 for none.
        let mut middle = vec![0; sides.len()];
        for (k, side) in sides.iter().enumerate() {
            work::tick();
            if uses[k] == 2 && edges.binary_search(side).is_err() {
                let (u, v) = halfway(mesh.uv_nodes[side.0 - 1], mesh.uv_nodes[side.1 - 1]);
                let at = surface.d0(u, v)?;
                mesh.nodes.push(at);
                mesh.uv_nodes.push(Pnt2d::new(u, v));
                middle[k] = mesh.nodes.len();
            }
        }
        if middle.iter().all(|&n| n == 0) {
            return Ok(false);
        }
        let mut out = Vec::with_capacity(mesh.triangles.len() + 3 * sides.len());
        for &t in &mesh.triangles {
            work::tick();
            let m = sides_of(t).map(|side| sides.binary_search(&side).map_or(0, |k| middle[k]));
            divide(t, m, &mut out);
        }
        mesh.triangles = out;
        mesh.remove_normals();
        mesh.update_cached_min_max();
        Ok(true)
    }

    /// The sides of triangles that lie on an edge, sorted.
    fn lines_of_edges(&self) -> Vec<Side> {
        if let Some(known) = &self.on_edges {
            return known.clone();
        }
        let mut out = Vec::new();
        for edge in Explorer::find(&self.face, ShapeEnum::Edge) {
            work::tick();
            let edge = Edge::from_shape_unchecked(edge);
            for orientation in [Orientation::Forward, Orientation::Reversed] {
                // (An edge that a face has twice, as a cylinder its seam, has two lines.)
                let edge = edge.oriented(orientation);
                let here = Location::default();
                if let Some(line) = tool::polygon_on_triangulation(&edge, Some(&self.mesh), &here) {
                    out.extend(sides_along(&line.nodes));
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// A side of a triangle by its nodes, the smaller first.
pub(crate) type Side = (usize, usize);

fn side(a: usize, b: usize) -> Side {
    (a.min(b), a.max(b))
}

/// Those between the nodes of a line.
pub(crate) fn sides_along(nodes: &[usize]) -> impl Iterator<Item = Side> + '_ {
    nodes.windows(2).map(|n| side(n[0], n[1]))
}

fn sides_of([a, b, c]: [usize; 3]) -> [Side; 3] {
    [side(a, b), side(b, c), side(c, a)]
}

fn halfway(p: Pnt2d, q: Pnt2d) -> (f64, f64) {
    (0.5 * (p.x() + q.x()), 0.5 * (p.y() + q.y()))
}

/// The pieces of triangle `t`, `m` being the nodes in the middle of its sides (0: none).
fn divide(t: [usize; 3], m: [usize; 3], out: &mut Vec<[usize; 3]>) {
    let turned = |v: [usize; 3], k: usize| [v[k], v[(k + 1) % 3], v[(k + 2) % 3]];
    match m.iter().filter(|&&n| n != 0).count() {
        0 => out.push(t),
        3 => out.extend([
            [t[0], m[0], m[2]],
            [t[1], m[1], m[0]],
            [t[2], m[2], m[1]],
            m,
        ]),
        count => {
            // Turned so that the first side is split and the last is not.
            let first = (0..3).find(|&k| m[k] != 0 && m[(k + 2) % 3] == 0);
            let ([a, b, c], [ab, bc, _]) =
                (turned(t, first.unwrap_or(0)), turned(m, first.unwrap_or(0)));
            out.push([a, ab, c]);
            if count == 1 {
                out.push([ab, b, c]);
            } else {
                out.extend([[ab, b, bc], [ab, bc, c]]);
            }
        }
    }
}

/// What has to be done for each face of a mesh, on all cores. The first failure in the order of the faces is the one told.
pub(crate) fn for_faces<T: Send>(
    faces: &[MeshedFace],
    work: impl Fn(&MeshedFace) -> Answer<T> + Sync,
) -> Answer<Vec<T>> {
    let mut faces: Vec<&MeshedFace> = faces.iter().collect();
    occt_parallel::map_mut(
        true,
        false,
        &mut faces,
        &mut (),
        || (),
        |_, _, face| work(face),
    )
    .into_iter()
    .collect()
}

// ---- faces without triangles ---------------------------------------------------------------------------
// The mesher leaves a face it cannot mesh without triangles. Mostly nothing is missing: the face is a sliver between two
// edges that meet within their tolerance. But it may as well be the floor of a small hole, or one of many small faces that
// make a wall. How large it is does not tell. So the edge of the gap is looked at, the sides of the triangles around all the
// faces that lie together there: it is no gap where each side has another one beside it that runs the other way.

/// A gap no wider than this (mm) is none.
const GAP: f64 = 1e-4;
/// A gap with more sides than so many is not looked at.
const MANY_SIDES: usize = 4000;

/// A side of a triangle on an edge, as it runs round the triangle.
#[derive(Clone, Copy)]
struct Border {
    from: XYZ,
    to: XYZ,
}

impl Border {
    fn length(&self) -> f64 {
        (self.to - self.from).modulus()
    }

    fn distance(&self, p: XYZ) -> f64 {
        let along = self.to - self.from;
        let size = along.square_modulus();
        let t = if size > 0.0 {
            ((p - self.from).dot(along) / size).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (self.from + along * t - p).modulus()
    }

    /// Whether all of this has one of `sides` beside it that does not run its way.
    fn is_met(&self, sides: &[Border]) -> bool {
        work::ticks(sides.len() / 16 + 1);
        // (How far a point is from a side has no greatest value between two points.)
        let met = sides.iter().any(|other| {
            let way = (self.to - self.from).dot(other.to - other.from);
            way <= 1e-6 * self.length() * other.length()
                && other.distance(self.from) <= GAP
                && other.distance(self.to) <= GAP
        });
        let middle = (self.from + self.to) * 0.5;
        // Far from the origin a short side has no point between its ends: halving it would not end.
        met || (self.length() > 0.01 * GAP
            && middle != self.from
            && middle != self.to
            && Border {
                to: middle,
                ..*self
            }
            .is_met(sides)
            && Border {
                from: middle,
                ..*self
            }
            .is_met(sides))
    }
}

/// How many faces of `s` have no triangles and leave a hole.
pub(crate) fn faces_missing(s: &Shape) -> Answer<usize> {
    let mut bare = IndexedMapOfShape::default();
    for face in Explorer::find(s, ShapeEnum::Face) {
        work::tick();
        if triangles_on(&face) == 0 {
            bare.add(&face);
        }
    }
    if bare.is_empty() {
        return Ok(0);
    }
    let mut on = IndexedDataMapOfShapeListOfShape::default();
    map_shapes_and_unique_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, &mut on, false);
    // Those that share an edge are one gap.
    let mut gap: Vec<usize> = (0..=bare.extent()).collect();
    for k in 1..=bare.extent() {
        work::tick();
        for edge in Explorer::find(bare.find_key(k), ShapeEnum::Edge) {
            work::tick();
            for face in on.seek(&edge).into_iter().flatten() {
                work::tick();
                let other = bare.find_index(face);
                if other != 0 && gap[other] != gap[k] {
                    let (from, to) = (gap[other], gap[k]);
                    gap.iter_mut().filter(|g| **g == from).for_each(|g| *g = to);
                }
            }
        }
    }
    let mut gaps: BTreeMap<usize, Vec<&Shape>> = BTreeMap::new();
    for (face, gap) in bare.iter().zip(&gap[1..]) {
        work::tick();
        gaps.entry(*gap).or_default().push(face);
    }
    let mut missing = 0;
    for faces in gaps.values() {
        work::tick();
        if !closes_without(faces, &on)? {
            missing += faces.len();
        }
    }
    Ok(missing)
}

fn triangles_on(face: &Shape) -> usize {
    let mesh = tool::triangulation(&Face::from_shape_unchecked(face.clone())).0;
    mesh.map_or(0, |mesh| mesh.read().triangles.len())
}

/// Whether nothing is missing where the faces `bare`, which lie side by side, have no triangles. `on`: the faces on each
/// edge.
fn closes_without(bare: &[&Shape], on: &IndexedDataMapOfShapeListOfShape) -> Answer<bool> {
    let mut edges = IndexedMapOfShape::default();
    let mut area = 0.0;
    for face in bare {
        work::tick();
        area += area_integral(face)?.value;
        map_shapes(face, ShapeEnum::Edge, &mut edges);
    }
    let mut sides = Vec::new();
    for edge in edges.iter() {
        work::tick();
        if tool::degenerated(&Edge::from_shape_unchecked(edge.clone())) {
            continue;
        }
        let mut uses = 0;
        for face in on.seek(edge).into_iter().flatten() {
            work::tick();
            let meshed = triangles_on(face) > 0;
            for own in Explorer::find(face, ShapeEnum::Edge).filter(|e| e.is_same(edge)) {
                work::tick();
                uses += 1;
                if meshed && !add_borders(own, face, &mut sides) {
                    return Ok(false);
                }
            }
        }
        if uses < 2 {
            return Ok(false); // the end of a sheet
        }
    }
    let around: f64 = sides.iter().map(Border::length).sum();
    // (A ball without triangles on a point of something has hardly an edge, but it is there.)
    Ok(sides.len() <= MANY_SIDES
        && area <= GAP * (around + GAP)
        && sides.iter().all(|side| side.is_met(&sides)))
}

/// Adds the sides that the triangles of `face` have on `edge`, where it runs the way it does in `face`. False where they
/// have none.
fn add_borders(edge: Shape, face: &Shape, sides: &mut Vec<Border>) -> bool {
    let reversed = edge.orientation() == Orientation::Reversed;
    let (mesh, at) = tool::triangulation(&Face::from_shape_unchecked(face.clone()));
    let line =
        tool::polygon_on_triangulation(&Edge::from_shape_unchecked(edge), mesh.as_ref(), &at);
    let (Some(mesh), Some(line)) = (mesh, line) else {
        return false;
    };
    let mesh = mesh.read();
    let corner = |n: usize| mesh.nodes[n - 1].transformed(at.transformation()).xyz();
    for n in line.nodes.windows(2) {
        work::tick();
        let (from, to) = (corner(n[0]), corner(n[1]));
        let side = Border { from, to };
        let back = Border { from: to, to: from };
        sides.push(if reversed { back } else { side });
    }
    true
}

/// The triangles of all faces of `s` in one list, as they lie in space: the corners, and by triangle its three. The normal
/// of a triangle points out of the body.
#[derive(Debug, Default)]
pub(crate) struct Triangles {
    pub corners: Vec<Pnt>,
    pub triangles: Vec<[u32; 3]>,
    /// By triangle the face it is of, as the faces of `s` come.
    pub faces: Vec<u32>,
}

pub(crate) fn triangles_of(s: &Shape) -> Answer<Triangles> {
    let mut out = Triangles::default();
    for (k, face) in (0..).zip(Explorer::find(s, ShapeEnum::Face)) {
        work::tick();
        let reversed = face.orientation() == Orientation::Reversed;
        let (mesh, at) = tool::triangulation(&Face::from_shape_unchecked(face));
        if let Some(mesh) = mesh {
            out.add(&mesh.read(), &at, reversed, k)?;
        }
    }
    Ok(out)
}

impl Triangles {
    fn add(
        &mut self,
        mesh: &Triangulation,
        at: &Location,
        reversed: bool,
        face: u32,
    ) -> Answer<()> {
        let Ok(base) = u32::try_from(self.corners.len() + mesh.nodes.len()) else {
            fail!("the mesh has more than 2^32 corners");
        };
        let base = base - mesh.nodes.len() as u32;
        let place = (!at.is_identity()).then(|| at.transformation());
        self.corners.extend(mesh.nodes.iter().map(|p| match place {
            Some(place) => p.transformed(place),
            None => *p,
        }));
        self.triangles.extend(mesh.triangles.iter().map(|&t| {
            let [a, b, c] = t.map(|n| base + n as u32 - 1);
            if reversed {
                [a, c, b]
            } else {
                [a, b, c]
            }
        }));
        self.faces.resize(self.triangles.len(), face);
        Ok(())
    }
}
