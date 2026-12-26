//! The display mesh of a body, made face by face (`display_meshes.rs` of `datum-occt` says what is kept, and why the result
//! does not depend on it).
//!
//! The edges of a body are cut into lines first, all together. That settles the points that neighbouring faces share. Then
//! every face is meshed for itself, from its LOCAL FACE: a copy of the face and of its border as they would be with the
//! reference point of the surface at the origin, every coordinate rounded to a fine grid. A face that only stands elsewhere in
//! the body has the same local face, although moving it rounded each of its numbers anew. What is made of a local face is a
//! function of its bytes, and they are its key.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder2::modifier::{CopyModification, Modification, Modifier, NewSurface};
use occt_extrema::gcpnts::{AbscissaPoint, QuasiUniformDeflection};
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{
    Curve, CurveType, GeomAdaptorCurve, HCurve, Shape as Continuous, Surface, SurfaceType,
};
use occt_gp::{Ax3, Pnt, Pnt2d, Trsf, Vec3, XYZ};
use occt_mesh::data::{EdgeData, ModelData, WireData, STATUS_FAILURE};
use occt_mesh::edge_discret::discretize_edges;
use occt_mesh::model_builder::ShapeVisitor;
use occt_mesh::model_healer::heal_model;
use occt_mesh::model_pre_processor::pre_process_model;
use occt_mesh::MeshAlgo;
use occt_parallel::work;
use occt_topo::brep::{tool, Continuity};
use occt_topo::top_exp::{map_shapes, map_shapes_and_ancestors};
use occt_topo::top_tools::IndexedDataMapOfShapeListOfShape;
use occt_topo::{
    Builder, Edge, Explorer, Face, IndexedMapOfShape, Location, Orientation, Shape, ShapeEnum,
    Vertex, Wire,
};

use super::{BodyRaw, EdgeRaw, FacePartRaw, FaceRaw, OcctCtx, OwnFrameRaw};
use crate::bounds::{tight_box, wide_box};
use crate::brep::{bytes_of, pose_of};
use crate::context::{private_copy, UniquePtr};
use crate::error::{called, fail, Answer, Result};
use crate::integral::area_properties;
use crate::meshed::{asked, sides_along, MeshedFace};

const OP: &str = "display_mesh";

/// Two faces whose normals differ by less than this along their common edge (1 degree) meet smoothly.
const SMOOTH_ANGLE: f64 = 0.0174532925199433;

/// The grid of a local face's coordinates (mm): far below any tolerance a mesh is made with, far above what a move leaves in
/// the last digits.
const GRID: f64 = 1.0 / (1 << 24) as f64;

/// A side of a surface is collapsed where it is shorter than this part of the other one. A local face has its parameters on a
/// grid of at least 2^-31 of what the face takes up of them, so its points at the tip of a cone lie that far off the tip.
const COLLAPSED: f64 = 1e-7;

/// A body in its own frame on the way to its display mesh. It is only read once it is made, by several
/// threads: a private copy of the shape with its edges cut into lines, its faces and edges by number, and how
/// the keys of faces are digested (`Digests::face_key` of the context).
pub struct DisplayModel {
    deflection: f64,
    shape: Shape,
    faces: IndexedMapOfShape,
    edges: IndexedMapOfShape,
    /// The faces at their places in `faces`.
    model: ModelData,
    key: fn(&[u8]) -> [u8; 32],
}

impl std::fmt::Debug for DisplayModel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "DisplayModel of {} faces", self.faces.extent())
    }
}

fn on_grid(x: f64, grid: f64) -> f64 {
    (x / grid).round() * grid + 0.0 // no negative zero
}

/// `x` rounded up to a number of nine binary digits.
fn rounded_up(x: f64) -> f64 {
    if !(x.is_normal() && x > 0.0) {
        return x;
    }
    let step = 2.0_f64.powi(x.log2().floor() as i32 - 8);
    (x / step).ceil() * step
}

/// The numbers from 0 to `n`, each worked on by one of all cores. The first failure in their order is the one told.
fn of_each<T: Send>(n: usize, make: impl Fn(usize) -> Answer<T> + Sync) -> Answer<Vec<T>> {
    let mut all: Vec<usize> = (0..n).collect();
    occt_parallel::map_mut(true, true, &mut all, &mut (), || (), |_, _, k| make(*k))
        .into_iter()
        .collect()
}

fn sub_shapes(s: &Shape, of: ShapeEnum) -> IndexedMapOfShape {
    let mut out = IndexedMapOfShape::default();
    map_shapes(s, of, &mut out);
    out
}

// ---- the local face --------------------------------------------------------------------------------------

/// The point of `face` that is the origin of its local face: it moves with the surface.
fn anchor_of(face: &Face) -> Answer<XYZ> {
    let (surface, at) = tool::surface(face);
    let p = match surface.as_deref() {
        Some(Surface::Plane(s)) => *s.position().location(),
        Some(Surface::Cylinder(s)) => *s.position().location(),
        Some(Surface::Cone(s)) => *s.position().location(),
        Some(Surface::Sphere(s)) => *s.position().location(),
        Some(Surface::Torus(s)) => *s.position().location(),
        Some(Surface::BSpline(s)) => s.pole(1, 1)?,
        Some(Surface::Bezier(s)) => s.pole(1, 1)?,
        _ => {
            let mut vertices =
                Explorer::find(face, ShapeEnum::Vertex).map(Vertex::from_shape_unchecked);
            return Ok(
                Iterator::next(&mut vertices).map_or(XYZ::default(), |v| tool::pnt(&v).xyz())
            );
        }
    };
    Ok(p.transformed(at.transformation()).xyz())
}

/// Copies a face to where the anchor is the origin, its coordinates on the grid. The poles and reference points of the usual
/// curves and surfaces are rounded. Any other keeps the digits it has, and is then found again only where it stood before.
struct ToLocal(XYZ);

const COPY: CopyModification = CopyModification {
    copy_geom: true,
    copy_mesh: false,
};

type Built<T> = std::result::Result<T, occt_brepbuilder2::Error>;

impl ToLocal {
    fn point(&self, p: &Pnt) -> Pnt {
        let [x, y, z] = (p.xyz() - self.0).to_array().map(|x| on_grid(x, GRID));
        Pnt::new(x, y, z)
    }

    fn back(&self) -> Trsf {
        let mut out = Trsf::default();
        out.set_translation(&Vec3::from_xyz(-self.0));
        out
    }

    fn surface(&self, s: &Surface, at: &Location) -> occt_geom::Result<Surface> {
        let mut s = s.transformed(at.transformation())?;
        match &mut s {
            Surface::Plane(s) => s.set_location(self.point(s.position().location())),
            Surface::Cylinder(s) => s.set_location(self.point(s.position().location())),
            Surface::Cone(s) => s.set_location(self.point(s.position().location())),
            Surface::Sphere(s) => s.set_location(self.point(s.position().location())),
            Surface::Torus(s) => s.set_location(self.point(s.position().location())),
            Surface::BSpline(s) => {
                for (i, j) in net(s.nb_u_poles(), s.nb_v_poles()) {
                    work::tick();
                    s.set_pole(i, j, self.point(&s.pole(i, j)?));
                }
            }
            Surface::Bezier(s) => {
                for (i, j) in net(s.nb_u_poles(), s.nb_v_poles()) {
                    work::tick();
                    s.set_pole(i, j, self.point(&s.pole(i, j)?))?;
                }
            }
            _ => s = s.transformed(&self.back())?,
        }
        Ok(s)
    }

    fn curve(&self, c: &Curve, at: &Location) -> occt_geom::Result<Curve> {
        let mut c = c.transformed(at.transformation())?;
        match &mut c {
            Curve::Line(c) => c.set_location(self.point(c.position().location())),
            Curve::Circle(c) => c.set_location(self.point(c.position().location())),
            Curve::Ellipse(c) => c.set_location(self.point(c.position().location())),
            Curve::Hyperbola(c) => c.set_location(self.point(c.position().location())),
            Curve::Parabola(c) => c.set_location(self.point(c.position().location())),
            Curve::BSpline(c) => {
                for i in 1..=c.nb_poles() {
                    work::tick();
                    c.set_pole(i, self.point(&c.pole(i)?))?;
                }
            }
            Curve::Bezier(c) => {
                for i in 1..=c.nb_poles() {
                    work::tick();
                    c.set_pole(i, self.point(&c.pole(i)?))?;
                }
            }
            _ => c = c.transformed(&self.back())?,
        }
        Ok(c)
    }
}

fn net(u: i32, v: i32) -> impl Iterator<Item = (i32, i32)> {
    (1..=u).flat_map(move |i| (1..=v).map(move |j| (i, j)))
}

impl Modification for ToLocal {
    fn new_surface(&self, f: &Face) -> Built<Option<NewSurface>> {
        let (surface, at) = tool::surface(f);
        let surface = surface.map(|s| self.surface(&s, &at)).transpose()?;
        Ok(Some(NewSurface {
            surface: surface.map(Into::into),
            loc: Location::default(),
            tol: rounded_up(tool::tolerance_face(f)),
            rev_wires: false,
            rev_face: false,
        }))
    }
    fn new_curve(&self, e: &Edge) -> Built<Option<(Option<HCurve>, Location, f64)>> {
        let (curve, at, _, _) = tool::curve(e);
        let curve = curve.map(|c| self.curve(&c, &at)).transpose()?;
        let tolerance = rounded_up(tool::tolerance_edge(e));
        Ok(Some((
            curve.map(Into::into),
            Location::default(),
            tolerance,
        )))
    }
    fn new_point(&self, v: &Vertex) -> Built<Option<(Pnt, f64)>> {
        let tolerance = rounded_up(tool::tolerance_vertex(v));
        Ok(Some((self.point(&tool::pnt(v)), tolerance)))
    }
    fn new_curve2d(
        &self,
        e: &Edge,
        f: &Face,
        new_e: &Edge,
        new_f: Option<&Face>,
    ) -> Built<Option<(Option<HCurve2d>, f64)>> {
        Ok((COPY.new_curve2d(e, f, new_e, new_f)?).map(|(c, tol)| (c, rounded_up(tol))))
    }
    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Built<Option<(f64, f64)>> {
        Ok((COPY.new_parameter(v, e)?).map(|(t, tol)| (t, rounded_up(tol))))
    }
    fn continuity(
        &self,
        e: &Edge,
        f1: &Face,
        f2: &Face,
        new_e: &Edge,
        new_f1: &Face,
        new_f2: &Face,
    ) -> Built<Continuity> {
        COPY.continuity(e, f1, f2, new_e, new_f1, new_f2)
    }
}

/// A face and its border as lines: all that a mesh and the facts of the face are made of.
struct LocalFace {
    face: Face,
    /// How far (mm) the mesh may lie off the surface, measured.
    limit: f64,
    /// The face alone, with the edges of its border: each once, even if the face lies on both sides of it.
    model: ModelData,
}

/// The edges of the border of face `k`, each once, in the order the wires come to them.
fn border_of(model: &ModelData, k: usize) -> Vec<usize> {
    let mut out = Vec::new();
    for &(edge, _) in model.faces[k].wires.iter().flat_map(|w| &w.edges) {
        work::tick();
        if !out.contains(&edge) {
            out.push(edge);
        }
    }
    out
}

impl LocalFace {
    fn of(m: &DisplayModel, k: usize) -> Answer<LocalFace> {
        let from = &m.model.faces[k];
        if from.is_set(STATUS_FAILURE) {
            fail!("face {k} could not be meshed");
        }
        let face = Face::from_shape_unchecked(m.faces.find_key(k + 1).clone());
        let local = ToLocal(anchor_of(&face)?);
        let mut copy = Modifier::new(&face);
        copy.perform(&local)?;
        let face = Face::from_shape_unchecked(copy.modified_shape(&face)?.clone());

        let mut model = ModelData::new(face.clone().into());
        // Always forward, as the mesher takes the faces of a shape.
        model.add_face(face.oriented(Orientation::Forward));
        let border = border_of(&m.model, k);
        for &e in &border {
            work::tick();
            let from = &m.model.edges[e];
            // The mesher looks at the points of an edge and at its tolerance, not at the edge itself.
            let blank = Builder.make_edge(None, rounded_up(tool::tolerance_edge(&from.edge)));
            let mut edge = EdgeData::new(blank);
            for (p, t) in from.curve.points.iter().zip(numbers()) {
                work::tick();
                edge.curve.add_point(local.point(p), t);
            }
            for side in from.pcurves.iter().filter(|side| side.face_idx == k) {
                work::tick();
                let to = edge.add_pcurve(0, side.orientation);
                for (uv, t) in side.points.iter().zip(numbers()) {
                    work::tick();
                    edge.pcurves[to].add_point(*uv, t);
                }
            }
            model.edges.push(edge);
        }
        round_parameters(&mut model.edges);
        for wire in &from.wires {
            work::tick();
            let mut to = WireData::new(Wire::default());
            to.status = wire.status;
            for &(edge, orientation) in &wire.edges {
                work::tick();
                let at = border.iter().position(|&e| e == edge);
                to.add_edge(at.unwrap_or_default(), orientation);
            }
            model.faces[0].wires.push(to);
        }
        let limit = (m.deflection - 4.0 * GRID).max(0.99 * m.deflection);
        model.faces[0].deflection = m.deflection;
        Ok(LocalFace { face, limit, model })
    }

    /// Everything that `part` reads, bit by bit.
    fn bytes(&self) -> Answer<Vec<u8>> {
        let mut out = bytes_of(&self.face, false)?;
        let mut put = |x: u64| out.extend(x.to_le_bytes());
        put(self.limit.to_bits());
        put(self.model.faces[0].deflection.to_bits());
        put(self.model.edges.len() as u64);
        for edge in &self.model.edges {
            work::tick();
            put(tool::tolerance_edge(&edge.edge).to_bits());
            put(edge.curve.len() as u64);
            for p in &edge.curve.points {
                work::tick();
                p.xyz()
                    .to_array()
                    .into_iter()
                    .for_each(|x| put(x.to_bits()));
            }
            put(edge.pcurves.len() as u64);
            for side in &edge.pcurves {
                work::tick();
                put(side.orientation as u64);
                put(side.len() as u64);
                for uv in &side.points {
                    work::tick();
                    put(uv.x().to_bits());
                    put(uv.y().to_bits());
                }
            }
        }
        for wire in &self.model.faces[0].wires {
            work::tick();
            put(u64::from(wire.status.cast_unsigned()));
            put(wire.edges.len() as u64);
            for &(edge, orientation) in &wire.edges {
                work::tick();
                put(edge as u64);
                put(orientation as u64);
            }
        }
        Ok(out)
    }

    /// The mesh, held to its limit, MEASURED, and the facts. The mesher keeps to a deflection only roughly. The border does: the
    /// links of an edge are chosen by how far they are from the faces beside it too. So what is over the limit is split inside
    /// of the face.
    fn part(mut self, ordinal: usize) -> Answer<FacePartRaw> {
        let face = &mut self.model.faces[0];
        let deflection = face.deflection;
        let params = asked(deflection);
        let kind = BRepAdaptorSurface::new(&face.face, false)?;
        face.surface = Some(occt_mesh::data::FaceSurface::new(kind));
        let kind = face
            .surface
            .as_ref()
            .map_or(SurfaceType::OtherSurface, |s| s.get_type());
        let found = MeshAlgo::get_algo(kind, &params).perform(face, 0, &self.model.edges, &params);
        found.store(face, &mut self.model.edges);
        if face.is_set(STATUS_FAILURE) {
            fail!("face {ordinal} could not be meshed");
        }
        let Some(mut meshed) = MeshedFace::of(&self.face)? else {
            fail!("face {ordinal} could not be meshed");
        };
        let borders = self.model.edges.iter().flat_map(|e| &e.pcurves);
        let mut sides: Vec<_> = borders
            .flat_map(|side| sides_along(&side.indices))
            .collect();
        sides.sort_unstable();
        sides.dedup();
        meshed.on_edges = Some(sides);
        let off = meshed.split_to(self.limit)?;
        if off > self.limit {
            fail!("face {ordinal} cannot be meshed closer to its surface than {off:.4} mm");
        }

        // Which nodes of the mesh are points of the border?
        let mesh = meshed.mesh.read();
        const INSIDE: u32 = u32::MAX;
        let mut on_border = vec![INSIDE; mesh.nodes.len()];
        let mut first = vec![0_u32];
        for edge in &self.model.edges {
            work::tick();
            first.push(first[first.len() - 1] + edge.curve.len() as u32);
        }
        // (A node on several edges belongs to the first one.)
        for (edge, first) in self.model.edges.iter().zip(&first) {
            for side in &edge.pcurves {
                work::tick();
                for (i, &node) in (0..).zip(&side.indices) {
                    work::tick();
                    if node != 0 && on_border[node - 1] == INSIDE {
                        on_border[node - 1] = first + i;
                    }
                }
            }
        }
        drop(mesh);
        let drawn = Drawing::of(&meshed, ordinal)?;
        let mut out = FacePartRaw {
            border: first[first.len() - 1],
            ..FacePartRaw::default()
        };
        let mut inner = out.border;
        for ((&node, p), normal) in drawn.nodes.iter().zip(&drawn.points).zip(&drawn.normals) {
            work::tick();
            if on_border[node - 1] == INSIDE {
                out.nodes.push(inner);
                inner += 1;
                out.inner.extend(p.to_array().map(|x| x as f32));
            } else {
                out.nodes.push(on_border[node - 1]);
            }
            out.normals.extend(normal.to_array().map(|x| x as f32));
        }
        out.tris = drawn.triangles.into_flattened();
        out.facts = facts_of(&self.face, &drawn.points, &drawn.normals)?;
        Ok(out)
    }
}

fn numbers() -> impl Iterator<Item = f64> {
    (0..).map(f64::from)
}

/// Puts the parameters of the border on a grid, which goes with how far the border reaches in them.
fn round_parameters(edges: &mut [EdgeData]) {
    let all = || {
        edges
            .iter()
            .flat_map(|e| &e.pcurves)
            .flat_map(|side| &side.points)
    };
    let grid = |of: fn(&Pnt2d) -> f64| {
        let low = all().map(of).fold(f64::INFINITY, f64::min);
        let high = all().map(of).fold(f64::NEG_INFINITY, f64::max);
        // (0.7: so that a range of a whole number does not fall on the step between two grids.)
        let range = 0.7 * (high - low);
        (range > 0.0 && range.is_finite()).then(|| 2.0_f64.powi(range.log2().floor() as i32 - 30))
    };
    let (u, v) = (grid(Pnt2d::x), grid(Pnt2d::y));
    let round = |x: f64, grid: Option<f64>| grid.map_or(x, |grid| on_grid(x, grid));
    for p in edges
        .iter_mut()
        .flat_map(|e| &mut e.pcurves)
        .flat_map(|side| &mut side.points)
    {
        *p = Pnt2d::new(round(p.x(), u), round(p.y(), v));
    }
}

// ---- the mesh and the facts of a local face ----------------------------------------------------------------

/// The triangles of a face with the normals of its exact surface. A corner on a point without a normal is there once for each
/// triangle, with the normal of that.
#[derive(Default)]
struct Drawing {
    /// Of the triangulation, counted from 1.
    nodes: Vec<usize>,
    points: Vec<XYZ>,
    normals: Vec<XYZ>,
    triangles: Vec<[u32; 3]>,
}

impl Drawing {
    fn of(face: &MeshedFace, ordinal: usize) -> Answer<Drawing> {
        let mesh = face.mesh.read();
        let surface = BRepAdaptorSurface::new(&face.face, false)?;
        let reversed = face.face.orientation() == Orientation::Reversed;
        let reach = |of: fn(&Pnt2d) -> f64| {
            let all = || mesh.uv_nodes.iter().map(of);
            all().fold(f64::NEG_INFINITY, f64::max) - all().fold(f64::INFINITY, f64::min)
        };
        let reach = (reach(Pnt2d::x), reach(Pnt2d::y));
        let mut out = Drawing::default();
        let mut vertex = vec![None; mesh.nodes.len()];
        for (k, uv) in mesh.uv_nodes.iter().enumerate() {
            work::tick();
            if let Some(normal) = outward_normal(&surface, *uv, reach, reversed)? {
                vertex[k] = Some(out.add(k + 1, mesh.nodes[k].xyz(), normal));
            }
        }
        for &[a, b, c] in &mesh.triangles {
            work::tick();
            let t = if reversed { [a, c, b] } else { [a, b, c] };
            let [p, q, r] = t.map(|n| mesh.nodes[n - 1].xyz());
            let cross = (q - p).crossed(r - p);
            let longest = (q - p)
                .modulus()
                .max((r - p).modulus())
                .max((r - q).modulus());
            // (Collapsed, as those with several nodes on the pole of a ball: nothing to draw.)
            if cross.modulus() > 1e-12 * longest {
                let normal = cross * (1.0 / cross.modulus());
                let t = t.map(|n| {
                    vertex[n - 1].unwrap_or_else(|| out.add(n, mesh.nodes[n - 1].xyz(), normal))
                });
                out.triangles.push(t);
            }
        }
        if out.triangles.is_empty() {
            fail!("face {ordinal} has only collapsed triangles");
        }
        Ok(out)
    }

    fn add(&mut self, node: usize, p: XYZ, normal: XYZ) -> u32 {
        self.nodes.push(node);
        self.points.push(p);
        self.normals.push(normal);
        self.points.len() as u32 - 1
    }
}

/// The unit normal of the surface at `uv` on the side out of the material. `None` where the surface has none: the tip of a
/// cone, a collapsed side of a spline. `reach`: how much of each parameter the face takes up.
fn outward_normal(
    s: &BRepAdaptorSurface,
    uv: Pnt2d,
    reach: (f64, f64),
    reversed: bool,
) -> Answer<Option<XYZ>> {
    let normal = if s.get_type() == SurfaceType::Sphere {
        // Also at the poles, where the parameters collapse.
        let ball = s.sphere()?;
        let out = s.d0(uv.x(), uv.y())?.xyz() - ball.location().xyz();
        if ball.position().direct() {
            out
        } else {
            -out
        }
    } else {
        let d = s.d1(uv.x(), uv.y())?;
        let (u, v) = (d.d1u.magnitude(), d.d1v.magnitude());
        // How long the face would be along each parameter with the surface as it is here. Where a side is collapsed that is
        // nothing, but for the rounding of the point's parameters.
        let (along_u, along_v) = (u * reach.0, v * reach.1);
        if !(u > 1e-9 && v > 1e-9 && along_u > COLLAPSED * along_v && along_v > COLLAPSED * along_u)
        {
            return Ok(None);
        }
        (d.d1u.xyz() * (1.0 / u)).crossed(d.d1v.xyz() * (1.0 / v))
    };
    let size = normal.modulus();
    let way = if reversed { -1.0 } else { 1.0 };
    Ok((size > 1e-9).then(|| normal * (way / size)))
}

/// The exact facts of `face`. Which side of a round wall the material is on is read from the normals of its mesh.
fn facts_of(face: &Face, points: &[XYZ], normals: &[XYZ]) -> Answer<FaceRaw> {
    let s = BRepAdaptorSurface::new(face, false)?;
    let mut out = FaceRaw {
        kind: s.get_type().as_i32() as u8,
        ..FaceRaw::default()
    };
    // (A round wall has a middle that it can face.)
    let (frame, round): (Ax3, bool) = match s.get_type() {
        SurfaceType::Plane => (*s.plane()?.position(), false),
        SurfaceType::Cylinder => {
            let c = s.cylinder()?;
            out.radius = c.radius();
            (*c.position(), true)
        }
        SurfaceType::Cone => {
            let c = s.cone()?;
            (out.radius, out.second) = (c.ref_radius(), c.semi_angle());
            (*c.position(), true)
        }
        SurfaceType::Sphere => {
            let c = s.sphere()?;
            out.radius = c.radius();
            (*c.position(), true)
        }
        SurfaceType::Torus => {
            let c = s.torus()?;
            (out.radius, out.second) = (c.major_radius(), c.minor_radius());
            (*c.position(), false)
        }
        _ => (Ax3::default(), false),
    };
    let (origin, axis) = (frame.location().xyz(), frame.direction().xyz());
    out.origin = origin.to_array();
    let turned = s.get_type() == SurfaceType::Plane
        && frame.direct() == (face.orientation() == Orientation::Reversed);
    out.axis = if turned { -axis } else { axis }.to_array();
    if round {
        // How far the normals point away from the middle, over the mesh.
        let away: f64 = (points.iter().zip(normals))
            .map(|(p, normal)| {
                let mut from = *p - origin;
                if s.get_type() != SurfaceType::Sphere {
                    from = from - axis * from.dot(axis);
                }
                from.dot(*normal)
            })
            .sum();
        out.internal = away < 0.0;
    }
    let measured = area_properties(face)?;
    out.area = measured.mass.value;
    out.centroid = measured.centre.to_array();
    if !(out.area.is_finite() && measured.centre.modulus().is_finite()) {
        fail!("a face could not be measured");
    }
    let (x0, y0, z0, x1, y1, z1) = tight_box(face)?.get()?;
    (out.bbox_min, out.bbox_max) = ([x0, y0, z0], [x1, y1, z1]);
    Ok(out)
}

// ---- the edges ---------------------------------------------------------------------------------------------

/// The unit normal of `face`, out of the material, at a part of the way along `edge`.
pub(crate) fn normal_on_edge(edge: &Edge, face: &Face, part: f64) -> Answer<Option<XYZ>> {
    let (Some(curve), first, last, _) = tool::curve_on_surface(edge, face) else {
        return Ok(None);
    };
    let uv = curve.d0(first + part * (last - first))?;
    let d = BRepAdaptorSurface::new(face, false)?.d1(uv.x(), uv.y())?;
    let normal = d.d1u.xyz().crossed(d.d1v.xyz());
    let size = normal.modulus();
    let way = if face.orientation() == Orientation::Reversed {
        -1.0
    } else {
        1.0
    };
    Ok((size > 1e-12).then(|| normal * (way / size)))
}

/// Whether the normals of the two faces differ by less than `angle` (rad) all along `edge`.
pub(crate) fn meet_smoothly(edge: &Edge, one: &Face, other: &Face, angle: f64) -> Answer<bool> {
    for part in [0.25, 0.5, 0.75] {
        let (Some(a), Some(b)) = (
            normal_on_edge(edge, one, part)?,
            normal_on_edge(edge, other, part)?,
        ) else {
            return Ok(false);
        };
        if a.crossed(b).modulus().atan2(a.dot(b)) >= angle {
            return Ok(false);
        }
    }
    Ok(true)
}

impl DisplayModel {
    fn face(&self, k: u32) -> Face {
        Face::from_shape_unchecked(self.faces.find_key(k as usize + 1).clone())
    }

    /// The exact facts of edge `k`, which lies between the faces `on`.
    fn edge_facts(&self, k: usize, on: &[u32]) -> Answer<EdgeRaw> {
        let edge = Edge::from_shape_unchecked(self.edges.find_key(k + 1).clone());
        let mut out = EdgeRaw::default();
        if tool::degenerated(&edge) {
            out.degenerate = true;
            return Ok(out);
        }
        let c = BRepAdaptorCurve::new(&edge)?;
        let (first, last) = (c.first_parameter(), c.last_parameter());
        out.kind = c.get_type() as u8;
        match c.get_type() {
            CurveType::Line => out.axis = c.line()?.direction().xyz().to_array(),
            CurveType::Circle => {
                let circle = c.circle()?;
                out.center = circle.location().xyz().to_array();
                out.axis = circle.axis().direction().xyz().to_array();
                out.radius = circle.radius();
                out.full = last - first > std::f64::consts::TAU - 1e-9;
            }
            _ => {}
        }
        out.first = c.d0(first)?.xyz().to_array();
        out.last = c.d0(last)?.xyz().to_array();
        out.length = AbscissaPoint::length(&curve_of(&edge, k)?, first, last, None)?;
        if !out.length.is_finite() {
            fail!("edge {k} could not be measured");
        }
        out.smooth = match on {
            [one, other] => {
                meet_smoothly(&edge, &self.face(*one), &self.face(*other), SMOOTH_ANGLE)?
            }
            _ => false,
        };
        Ok(out)
    }
}

fn curve_of(edge: &Edge, ordinal: usize) -> Answer<GeomAdaptorCurve> {
    let (curve, first, last) = tool::curve_transformed(edge)?;
    let Some(curve) = curve else {
        fail!("edge {ordinal} could not be measured");
    };
    Ok(GeomAdaptorCurve::with_bounds(&curve, first, last)?)
}

// ---- the bridge --------------------------------------------------------------------------------------------

/// Where shape `h` stands, and how large it is.
pub fn own_frame(ctx: &OcctCtx, h: usize) -> Result<OwnFrameRaw> {
    called(OP, || {
        let s = ctx.shape(h)?;
        let diagonal = wide_box(&s.located(Location::default()))?
            .square_extent()
            .sqrt();
        if !diagonal.is_finite() {
            fail!("the shape has no end");
        }
        let pose = pose_of(s.location())?;
        Ok(OwnFrameRaw { pose, diagonal })
    })
}

/// By face of shape `h`, the box of the face in its own frame turned by `rot` (row-major): six numbers.
pub fn turned_face_boxes(ctx: &OcctCtx, h: usize, rot: &[f64; 9]) -> Result<Vec<f64>> {
    called(OP, || {
        let [a, b, c, d, e, f, g, i, j] = *rot;
        let mut turn = Trsf::default();
        turn.set_values(a, b, c, 0.0, d, e, f, 0.0, g, i, j, 0.0)?;
        let turn = Location::new(&turn);
        let faces = sub_shapes(&ctx.shape(h)?.located(Location::default()), ShapeEnum::Face);
        let boxes = of_each(faces.extent(), |k| {
            let around = tight_box(&faces.find_key(k + 1).moved(&turn))?.get()?;
            Ok(<[f64; 6]>::from(around))
        })?;
        Ok(boxes.into_flattened())
    })
}

/// The body of shape `h` with its edges cut into lines, `deflection` (mm) from the curves at most.
pub fn new_display_model(
    ctx: &OcctCtx,
    h: usize,
    deflection: f64,
) -> Result<UniquePtr<DisplayModel>> {
    called(OP, || {
        if !(deflection > 0.0 && deflection.is_finite()) {
            fail!("linear deflection must be positive and finite");
        }
        let own = ctx.shape(h)?.located(Location::default());
        // The copy keeps the order of the sub-shapes: its ordinals are the shape's.
        let shape = private_copy(&own)?;
        let (faces, edges) = (
            sub_shapes(&shape, ShapeEnum::Face),
            sub_shapes(&shape, ShapeEnum::Edge),
        );
        if faces.is_empty() {
            fail!("the shape has no face");
        }
        let mut model = ModelData::new(shape.clone());
        let mut visitor = ShapeVisitor::new(&mut model);
        for (k, face) in faces.iter().enumerate() {
            work::tick();
            let face = Face::from_shape_unchecked(face.clone());
            if !tool::is_geometric_face(&face) {
                fail!("face {k} could not be meshed");
            }
            for edge in Explorer::find(&face, ShapeEnum::Edge) {
                work::tick();
                visitor.visit_edge(&Edge::from_shape_unchecked(edge));
            }
            visitor.visit_face(&face.oriented(Orientation::Forward))?;
        }
        let params = asked(deflection);
        discretize_edges(&mut model, &params);
        // Joins the ends of the edges around a face, and makes edges finer that cross each other.
        heal_model(&mut model, &params);
        pre_process_model(&mut model, &params)?;
        Ok(UniquePtr::new(DisplayModel {
            deflection,
            shape,
            faces,
            edges,
            model,
            key: ctx.digests.face_key,
        }))
    })
}

/// 32 bytes for each face: two faces with the same key have the same part.
pub fn face_keys(m: &DisplayModel) -> Result<Vec<u8>> {
    called(OP, || {
        let keys = of_each(m.faces.extent(), |k| {
            Ok((m.key)(&LocalFace::of(m, k)?.bytes()?))
        })?;
        Ok(keys.into_flattened())
    })
}

/// The mesh and the facts of face `k`.
pub fn face_part(m: &DisplayModel, k: u32) -> Result<FacePartRaw> {
    called(OP, || LocalFace::of(m, k as usize)?.part(k as usize))
}

/// The edges of the body, and where its faces are anchored.
pub fn display_body(m: &DisplayModel) -> Result<BodyRaw> {
    called(OP, || {
        let mut out = BodyRaw::default();
        let ordinal = |edge: &Edge| m.edges.find_index(edge) - 1;
        let mut lines = vec![None; m.edges.extent()];
        for edge in &m.model.edges {
            work::tick();
            lines[ordinal(&edge.edge)] = Some(edge);
        }
        let mut seam = vec![false; m.edges.extent()];
        for k in 0..m.faces.extent() {
            work::tick();
            let face = m.face(k as u32);
            out.anchors.extend(anchor_of(&face)?.to_array());
            let border = border_of(&m.model, k);
            out.border_counts.push(border.len() as u32);
            for edge in border.iter().map(|&e| &m.model.edges[e].edge) {
                work::tick();
                out.border_edges.push(ordinal(edge) as u32);
                seam[ordinal(edge)] |= tool::is_closed_on_face(edge, &face);
            }
        }
        let mut around = IndexedDataMapOfShapeListOfShape::default();
        map_shapes_and_ancestors(&m.shape, ShapeEnum::Edge, ShapeEnum::Face, &mut around);
        let on: Vec<Vec<u32>> = (m.edges.iter())
            .map(|edge| {
                let faces = around.seek(edge).into_iter().flatten();
                let mut on: Vec<u32> = faces.map(|f| m.faces.find_index(f) as u32 - 1).collect();
                on.sort_unstable();
                on.dedup();
                on
            })
            .collect();
        let edges = of_each(m.edges.extent(), |k| m.edge_facts(k, &on[k]))?;
        for (k, mut edge) in edges.into_iter().enumerate() {
            work::tick();
            let points = match lines[k] {
                Some(line) => line.curve.points.clone(),
                None if edge.degenerate => Vec::new(),
                // No face knows it.
                None => sampled(m.edges.find_key(k + 1), k, m.deflection)?,
            };
            edge.drawn = !edge.degenerate && !(seam[k] && on[k].len() == 1);
            edge.points = points.len() as u32;
            edge.faces = on[k].len() as u32;
            out.edge_points.extend(
                points
                    .iter()
                    .flat_map(|p| p.xyz().to_array().map(|x| x as f32)),
            );
            out.edge_faces.extend(&on[k]);
            out.edges.push(edge);
        }
        Ok(out)
    })
}

fn sampled(edge: &Shape, ordinal: usize, deflection: f64) -> Answer<Vec<Pnt>> {
    let curve = curve_of(&Edge::from_shape_unchecked(edge.clone()), ordinal)?;
    let (first, last) = (curve.first_parameter(), curve.last_parameter());
    let line = QuasiUniformDeflection::new(&curve, deflection, first, last, Continuous::C1)?;
    Ok((1..=line.nb_points()?)
        .map(|i| line.value(i))
        .collect::<std::result::Result<_, _>>()?)
}
