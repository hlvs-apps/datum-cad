//! What the viewer asks of the kernel, for [`OcctBackend`](crate::OcctBackend): meshes tagged
//! with face ordinals plus exact face and edge facts ([`Model`]), exact distances
//! between sub-shapes ([`closest_points`]), exact points of them ([`point_on`]) and pictures with
//! a colour per face ([`render_ids`]). The C++ side is `viewer.h`, with a bridge of its own so that it stays
//! apart from the modelling operations in `shim.cpp`.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use datum_core::assembly::Transform;
use datum_core::geom::display::{
    ClosestPoints, DisplayEdge, DisplayFace, EdgeCurve, FaceSurface, IdColored, PointRule,
    RenderView, SubShape,
};
use datum_core::geom::{BBox, GeometryError, GeometryResult, Handle};

#[cxx::bridge(namespace = "datum_occt")]
mod bridge {
    /// One face: `kind` is OCCT's `GeomAbs_SurfaceType`.
    struct FaceRaw {
        kind: u8,
        /// A point of the plane, the middle of a sphere or torus, a point on the axis.
        origin: [f64; 3],
        /// A plane's normal (out of the material), else the axis.
        axis: [f64; 3],
        /// Of a torus the major one.
        radius: f64,
        /// A cone's semi-angle (rad), a torus' minor radius.
        second: f64,
        internal: bool,
        area: f64,
        centroid: [f64; 3],
        bbox_min: [f64; 3],
        bbox_max: [f64; 3],
    }

    /// One edge: `kind` is OCCT's `GeomAbs_CurveType`.
    struct EdgeRaw {
        /// A single point in space (the apex of a cone).
        degenerate: bool,
        /// Neither that nor a seam.
        drawn: bool,
        kind: u8,
        /// A line's direction, a circle's axis.
        axis: [f64; 3],
        center: [f64; 3],
        radius: f64,
        full: bool,
        /// Where the curve begins and ends.
        first: [f64; 3],
        last: [f64; 3],
        length: f64,
        /// How many entries of `edge_points` / `edge_faces` are this edge's, in edge order.
        points: u32,
        faces: u32,
        smooth: bool,
    }

    /// Where a shape stands (row-major 3x4) and the diagonal of its box in its own frame.
    struct OwnFrameRaw {
        pose: [f64; 12],
        diagonal: f64,
    }

    /// The mesh and the facts of a face as seen from its anchor, the point it is moved with.
    /// Coordinates and indices are flat, three to a point or triangle.
    struct FacePartRaw {
        /// How many points the edges around the face have.
        border: u32,
        /// By vertex: which of them it is, or `border` + the number of a point of `inner`.
        nodes: Vec<u32>,
        inner: Vec<f32>,
        normals: Vec<f32>,
        tris: Vec<u32>,
        facts: FaceRaw,
    }

    /// What a body has besides the parts of its faces.
    struct BodyRaw {
        /// By face, flat.
        anchors: Vec<f64>,
        /// How many entries of `border_edges` are a face's, in face order: the edges around it,
        /// each once. Their points in this order are the points of its border.
        border_counts: Vec<u32>,
        border_edges: Vec<u32>,
        edges: Vec<EdgeRaw>,
        edge_points: Vec<f32>,
        edge_faces: Vec<u32>,
    }

    enum SubKindRaw {
        Whole,
        Face,
        Edge,
        Point,
    }

    struct SubShapeRaw {
        kind: SubKindRaw,
        handle: usize,
        ordinal: u32,
        point: [f64; 3],
    }

    struct ClosestRaw {
        distance: f64,
        a: [f64; 3],
        b: [f64; 3],
    }

    enum PointKindRaw {
        Middle,
        Plane,
        Foot,
        FootOnPlane,
        Crossing,
    }

    /// Only the fields its kind is about are read.
    struct PointRuleRaw {
        kind: PointKindRaw,
        from: [f64; 3],
        normal: [f64; 3],
        offset: f64,
        other: SubShapeRaw,
    }

    struct PointRaw {
        at: [f64; 3],
    }

    struct RenderViewRaw {
        direction: [f64; 3],
        up: [f64; 3],
        framed: bool,
        center: [f64; 3],
        height: f64,
        clipped: bool,
        normal: [f64; 3],
        offset: f64,
        flat: bool,
    }

    unsafe extern "C++" {
        include!("src/viewer.h");

        type OcctCtx = crate::ffi::OcctCtx;

        fn own_frame(ctx: &OcctCtx, h: usize) -> Result<OwnFrameRaw>;
        fn turned_face_boxes(ctx: &OcctCtx, h: usize, rot: &[f64; 9]) -> Result<Vec<f64>>;
        type DisplayModel;
        fn new_display_model(
            ctx: &OcctCtx,
            h: usize,
            deflection: f64,
        ) -> Result<UniquePtr<DisplayModel>>;
        fn face_keys(m: &DisplayModel) -> Result<Vec<u8>>;
        fn face_part(m: &DisplayModel, k: u32) -> Result<FacePartRaw>;
        fn display_body(m: &DisplayModel) -> Result<BodyRaw>;
        fn closest_points(ctx: &OcctCtx, a: &SubShapeRaw, b: &SubShapeRaw) -> Result<ClosestRaw>;
        fn point_on(
            ctx: &OcctCtx,
            on: &SubShapeRaw,
            rule: &PointRuleRaw,
            near: &[f64; 3],
        ) -> Result<PointRaw>;
        type PictureMeshes;
        fn new_picture_meshes() -> UniquePtr<PictureMeshes>;
        fn picture_deflection(
            ctx: &OcctCtx,
            handles: &[usize],
            view: &RenderViewRaw,
            w: usize,
            hgt: usize,
        ) -> Result<f64>;
        fn picture_mesh(
            ctx: &OcctCtx,
            meshes: &PictureMeshes,
            h: usize,
            deflection: f64,
        ) -> Result<()>;
        /// `colors`: RGB bytes, `color_counts[i]` of them for shape `i`, in order.
        #[allow(clippy::too_many_arguments)]
        fn render_ids(
            ctx: &OcctCtx,
            meshes: &PictureMeshes,
            handles: &[usize],
            colors: &[u8],
            color_counts: &[u32],
            view: &RenderViewRaw,
            deflection: f64,
            w: usize,
            hgt: usize,
            display: &str,
        ) -> Result<Vec<u8>>;
    }

    extern "Rust" {
        /// The key of a face: a digest of everything its part is made of.
        fn face_key(bytes: &[u8]) -> [u8; 32];
    }
}

use crate::display_meshes::{face_key, Body, BodyFace, FacePart, Key};
pub(crate) use bridge::{new_picture_meshes, OcctCtx, PictureMeshes};
use bridge::{PointKindRaw, PointRuleRaw, SubKindRaw, SubShapeRaw};

/// OCCT's `GeomAbs_SurfaceType` / `GeomAbs_CurveType` from the first kind without a variant
/// of its own.
const OTHER_SURFACES: [&str; 6] = [
    "bezier",
    "b-spline",
    "revolution",
    "extrusion",
    "offset",
    "other",
];
const OTHER_CURVES: [&str; 7] = [
    "ellipse",
    "hyperbola",
    "parabola",
    "bezier",
    "b-spline",
    "offset",
    "other",
];

fn named(names: &[&str], kind: u8, first: u8) -> String {
    let at = usize::from(kind.saturating_sub(first));
    names.get(at).copied().unwrap_or("other").to_string()
}

fn err(e: cxx::Exception) -> GeometryError {
    GeometryError::new(e.what())
}

fn face(f: &bridge::FaceRaw) -> DisplayFace {
    let (origin, axis, radius, internal) = (f.origin, f.axis, f.radius, f.internal);
    DisplayFace {
        surface: match f.kind {
            0 => FaceSurface::Plane {
                origin,
                normal: axis,
            },
            1 => FaceSurface::Cylinder {
                origin,
                axis,
                radius,
                internal,
            },
            2 => FaceSurface::Cone {
                origin,
                axis,
                radius,
                semi_angle: f.second,
                internal,
            },
            3 => FaceSurface::Sphere {
                center: origin,
                radius,
                internal,
            },
            4 => FaceSurface::Torus {
                center: origin,
                axis,
                major_radius: radius,
                minor_radius: f.second,
            },
            kind => FaceSurface::Other {
                kind: named(&OTHER_SURFACES, kind, 5),
            },
        },
        area: f.area,
        centroid: f.centroid,
        bbox_min: f.bbox_min,
        bbox_max: f.bbox_max,
    }
}

fn curve(e: &bridge::EdgeRaw) -> EdgeCurve {
    if e.degenerate {
        return EdgeCurve::Other {
            kind: "point".into(),
        };
    }
    match e.kind {
        0 => EdgeCurve::Line { direction: e.axis },
        1 => EdgeCurve::Circle {
            center: e.center,
            axis: e.axis,
            radius: e.radius,
            full: e.full,
        },
        kind => EdgeCurve::Other {
            kind: named(&OTHER_CURVES, kind, 2),
        },
    }
}

/// Where shape `h` stands and the diagonal of its box in its own frame.
pub(crate) fn own_frame(ctx: &OcctCtx, h: usize) -> GeometryResult<(Transform, f64)> {
    let own = bridge::own_frame(ctx, h).map_err(err)?;
    Ok((crate::pose_from_rows(&own.pose), own.diagonal))
}

/// The box of every face of shape `h` turned by `rot` in its own frame.
pub(crate) fn turned_face_boxes(
    ctx: &OcctCtx,
    h: usize,
    rot: &[[f64; 3]; 3],
) -> GeometryResult<Vec<BBox>> {
    let [a, b, c] = *rot;
    let rows = [a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]];
    let boxes = bridge::turned_face_boxes(ctx, h, &rows).map_err(err)?;
    let boxes = boxes.as_chunks::<6>().0.iter();
    Ok(boxes
        .map(|&[x0, y0, z0, x1, y1, z1]| BBox {
            min: [x0, y0, z0],
            max: [x1, y1, z1],
        })
        .collect())
}

/// A body in its own frame while its display mesh is made.
pub(crate) struct Model(cxx::UniquePtr<bridge::DisplayModel>);

// SAFETY: a model owns a private copy of its shape and everything made of it; the kernel's
// reference counts are atomic. Through `&Model` it is only read: `face_keys`, `face_part` and
// `display_body` work on copies of what they change.
unsafe impl Send for Model {}
unsafe impl Sync for Model {}

impl Model {
    /// Shape `h` with its edges discretised to `deflection` mm.
    pub(crate) fn new(ctx: &OcctCtx, h: usize, deflection: f64) -> GeometryResult<Model> {
        let model = bridge::new_display_model(ctx, h, deflection).map_err(err)?;
        Ok(Model(model))
    }

    /// The key of every face, in face order.
    pub(crate) fn face_keys(&self) -> GeometryResult<Vec<Key>> {
        let keys = bridge::face_keys(&self.0).map_err(err)?;
        Ok(keys.as_chunks::<32>().0.to_vec())
    }

    /// Mesh and measure face `k`.
    pub(crate) fn part(&self, k: u32) -> GeometryResult<FacePart> {
        let raw = bridge::face_part(&self.0, k).map_err(err)?;
        Ok(FacePart {
            border: raw.border,
            nodes: raw.nodes,
            inner: raw.inner.as_chunks::<3>().0.to_vec(),
            normals: raw.normals.as_chunks::<3>().0.to_vec(),
            tris: raw.tris.as_chunks::<3>().0.to_vec(),
            facts: face(&raw.facts),
        })
    }

    /// The body of these faces, `parts` by face.
    pub(crate) fn body(&self, parts: &[(Key, Arc<FacePart>)]) -> GeometryResult<Body> {
        let raw = bridge::display_body(&self.0).map_err(err)?;
        let mut points = raw.edge_points.as_chunks::<3>().0.iter().copied();
        let mut around = raw.edge_faces.iter().copied();
        let edges = (raw.edges.iter())
            .map(|e| DisplayEdge {
                curve: curve(e),
                length: e.length,
                ends: [e.first, e.last],
                points: points.by_ref().take(e.points as usize).collect(),
                faces: around.by_ref().take(e.faces as usize).collect(),
                smooth: e.smooth,
            })
            .collect();
        let mut out = Body {
            parts: Vec::new(),
            faces: Vec::with_capacity(parts.len()),
            edges,
            drawn: raw.edges.iter().map(|e| e.drawn).collect(),
        };
        let mut border = raw.border_edges.iter().copied();
        let anchors = raw.anchors.as_chunks::<3>().0;
        let mut nth: BTreeMap<Key, u32> = BTreeMap::new();
        for ((key, part), (anchor, n)) in parts.iter().zip(anchors.iter().zip(&raw.border_counts)) {
            let part = *nth.entry(*key).or_insert_with(|| {
                out.parts.push((*key, Arc::clone(part)));
                out.parts.len() as u32 - 1
            });
            out.faces.push(BodyFace {
                part,
                anchor: *anchor,
                border: border.by_ref().take(*n as usize).collect(),
            });
        }
        Ok(out)
    }
}

/// What several meshing threads read at once.
struct Shared<'a, T>(&'a T);

// SAFETY: the threads call only `bridge::own_frame`, `bridge::new_display_model`,
// `bridge::turned_face_boxes`, `bridge::picture_mesh` and `OcctCtx::brep_write` through it. These
// read the arena and its shapes and mesh a private copy, as `MeshCtx` does for the collision
// meshes, or write a shape to bytes, as `mesh_keys` does; `PictureMeshes` is locked inside. The batch borrows both for its whole run, so nothing else changes them
// meanwhile.
unsafe impl<T> Sync for Shared<'_, T> {}

impl<T> Shared<'_, T> {
    /// Through a method, so a closure captures the whole `Shared`.
    fn get(&self) -> &T {
        self.0
    }
}

/// `make` for each of the `costs` (by its place), the dearest first, on as many threads as there
/// are cores; the results in order. (The dearest first, so no thread starts on one when the others
/// are done.)
pub(crate) fn on_all_cores<T: Send>(
    ctx: &OcctCtx,
    costs: &[usize],
    make: impl Fn(&OcctCtx, usize) -> GeometryResult<T> + Sync,
) -> Vec<GeometryResult<T>> {
    let mut order: Vec<usize> = (0..costs.len()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(costs[i]));
    let ctx = Shared(ctx);
    let slots: Vec<Mutex<Option<GeometryResult<T>>>> =
        costs.iter().map(|_| Mutex::new(None)).collect();
    let next = AtomicUsize::new(0);
    let work = || {
        while let Some(&i) = order.get(next.fetch_add(1, Ordering::Relaxed)) {
            let made = make(ctx.get(), i);
            *slots[i].lock().unwrap_or_else(|e| e.into_inner()) = Some(made);
        }
    };
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    std::thread::scope(|scope| {
        for _ in 1..threads.min(costs.len()) {
            // A thread that cannot be started leaves its share to the others.
            let _ = std::thread::Builder::new()
                .name("datum-display-mesh".into())
                .stack_size(crate::MESH_WORKER_STACK_BYTES)
                .spawn_scoped(scope, work);
        }
        work();
    });
    slots
        .into_iter()
        .map(|s| {
            s.into_inner()
                .unwrap_or_else(|e| e.into_inner())
                .unwrap_or_else(|| Err(GeometryError::new("a shape was not meshed")))
        })
        .collect()
}

/// `mesh` for each of `handles` (by its place), [`on_all_cores`].
pub(crate) fn side_by_side<T: Send>(
    ctx: &OcctCtx,
    handles: &[usize],
    mesh: impl Fn(&OcctCtx, usize) -> GeometryResult<T> + Sync,
) -> Vec<GeometryResult<T>> {
    let mut costs = ctx.face_counts(handles).unwrap_or_default();
    costs.resize(handles.len(), 0);
    on_all_cores(ctx, &costs, mesh)
}

/// `GeometryBackend::save_shape`: the exact bytes of the geometry cache, sealed with a checksum. A
/// build writes every body, and few are ever asked about: whoever reads one looks whether it is
/// the shape that was meant (`display/query.rs`).
pub(crate) fn save_shape(ctx: &OcctCtx, h: Handle, path: &Path) -> GeometryResult<()> {
    let bytes = crate::geom_cache::seal(&ctx.brep_write(h.0).map_err(err)?);
    crate::write_atomically(path, |staged| {
        std::fs::write(staged, &bytes)
            .map_err(|e| GeometryError::new(format!("write {}: {e}", path.display())))
    })
}

/// `GeometryBackend::save_shapes`.
pub(crate) fn save_shapes(ctx: &OcctCtx, shapes: &[(Handle, PathBuf)]) -> Vec<GeometryResult<()>> {
    let handles: Vec<usize> = shapes.iter().map(|(h, _)| h.0).collect();
    side_by_side(ctx, &handles, |ctx, i| {
        let (h, path) = &shapes[i];
        save_shape(ctx, *h, path)
    })
}

/// `GeometryBackend::closest_points`.
pub(crate) fn closest_points(
    ctx: &OcctCtx,
    a: SubShape,
    b: SubShape,
) -> GeometryResult<ClosestPoints> {
    let found = bridge::closest_points(ctx, &raw(a), &raw(b)).map_err(err)?;
    Ok(ClosestPoints {
        distance: found.distance,
        a: found.a,
        b: found.b,
    })
}

fn raw(s: SubShape) -> SubShapeRaw {
    let (kind, handle, ordinal, point) = match s {
        SubShape::Whole(h) => (SubKindRaw::Whole, h.0, 0, [0.0; 3]),
        SubShape::Face(h, k) => (SubKindRaw::Face, h.0, k, [0.0; 3]),
        SubShape::Edge(h, k) => (SubKindRaw::Edge, h.0, k, [0.0; 3]),
        SubShape::Point(p) => (SubKindRaw::Point, 0, 0, p),
    };
    SubShapeRaw {
        kind,
        handle,
        ordinal,
        point,
    }
}

/// `GeometryBackend::point_on`.
pub(crate) fn point_on(
    ctx: &OcctCtx,
    on: SubShape,
    rule: PointRule,
    near: [f64; 3],
) -> GeometryResult<[f64; 3]> {
    let nothing = [0.0; 3];
    let (kind, from, normal, offset, other) = match rule {
        PointRule::Middle => (PointKindRaw::Middle, nothing, nothing, 0.0, on),
        PointRule::OnPlane { normal, offset } => (PointKindRaw::Plane, nothing, normal, offset, on),
        PointRule::Foot { from } => (PointKindRaw::Foot, from, nothing, 0.0, on),
        PointRule::FootOnPlane {
            from,
            normal,
            offset,
        } => (PointKindRaw::FootOnPlane, from, normal, offset, on),
        PointRule::Crossing(other) => (PointKindRaw::Crossing, nothing, nothing, 0.0, other),
    };
    let rule = PointRuleRaw {
        kind,
        from,
        normal,
        offset,
        other: raw(other),
    };
    let found = bridge::point_on(ctx, &raw(on), &rule, &near).map_err(err)?;
    Ok(found.at)
}

/// `GeometryBackend::render_ids`.
pub(crate) fn render_ids(
    ctx: &OcctCtx,
    meshes: &PictureMeshes,
    items: &[IdColored],
    view: &RenderView,
    w: u32,
    hgt: u32,
) -> GeometryResult<Vec<u8>> {
    let handles: Vec<usize> = items.iter().map(|i| i.shape.0).collect();
    let colors: Vec<u8> = items
        .iter()
        .flat_map(|i| i.colors.iter().flatten().copied())
        .collect();
    let counts: Vec<u32> = items
        .iter()
        .map(|i| u32::try_from(i.colors.len()))
        .collect::<Result<_, _>>()
        .map_err(|_| GeometryError::new("render_ids: too many colours"))?;
    let (center, height) = view.frame.unwrap_or(([0.0; 3], 0.0));
    let (normal, offset) = view.clip.unwrap_or(([0.0; 3], 0.0));
    let raw = bridge::RenderViewRaw {
        direction: view.direction,
        up: view.up,
        framed: view.frame.is_some(),
        center,
        height,
        clipped: view.clip.is_some(),
        normal,
        offset,
        flat: view.flat,
    };
    let display = crate::display::for_render().map_err(GeometryError::new)?;
    let (w, hgt) = (w as usize, hgt as usize);
    let deflection = bridge::picture_deflection(ctx, &handles, &raw, w, hgt).map_err(err)?;
    let kept = Shared(meshes);
    side_by_side(ctx, &handles, |ctx, i| {
        bridge::picture_mesh(ctx, kept.get(), handles[i], deflection).map_err(err)
    })
    .into_iter()
    .collect::<GeometryResult<()>>()?;
    let rgb = bridge::render_ids(
        ctx, meshes, &handles, &colors, &counts, &raw, deflection, w, hgt, &display,
    )
    .map_err(err)?;
    if rgb.len() != w * hgt * 3 {
        return Err(GeometryError::new(format!(
            "render_ids: expected {} RGB bytes for {w}x{hgt}, got {}",
            w * hgt * 3,
            rgb.len()
        )));
    }
    Ok(rgb)
}
