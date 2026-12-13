//! What the viewer asks of the kernel, for [`OcctBackend`](crate::OcctBackend): a mesh tagged
//! with face ordinals plus exact face and edge facts ([`display_mesh`]), exact distances
//! between sub-shapes ([`closest_points`]) and pictures with a colour per face
//! ([`render_ids`]). The C++ side is `viewer.h`, with a bridge of its own so that it stays
//! apart from the modelling operations in `shim.cpp`.

use datum_core::geom::display::{
    ClosestPoints, DisplayEdge, DisplayFace, DisplayMesh, EdgeCurve, FaceSurface, IdColored,
    RenderView, SubShape,
};
use datum_core::geom::{GeometryError, GeometryResult};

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
        kind: u8,
        /// A line's direction, a circle's axis.
        axis: [f64; 3],
        center: [f64; 3],
        radius: f64,
        full: bool,
        length: f64,
        /// How many entries of `edge_points` / `edge_faces` are this edge's, in edge order.
        points: u32,
        faces: u32,
        smooth: bool,
    }

    /// Coordinates and indices are flat, three to a point or triangle.
    struct MeshRaw {
        positions: Vec<f64>,
        normals: Vec<f64>,
        tris: Vec<u32>,
        tri_face: Vec<u32>,
        faces: Vec<FaceRaw>,
        edges: Vec<EdgeRaw>,
        edge_points: Vec<f64>,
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

        fn display_mesh(ctx: &OcctCtx, h: usize, deflection: f64) -> Result<MeshRaw>;
        fn closest_points(ctx: &OcctCtx, a: &SubShapeRaw, b: &SubShapeRaw) -> Result<ClosestRaw>;
        /// `colors`: RGB bytes, `color_counts[i]` of them for shape `i`, in order.
        #[allow(clippy::too_many_arguments)]
        fn render_ids(
            ctx: &OcctCtx,
            handles: &[usize],
            colors: &[u8],
            color_counts: &[u32],
            view: &RenderViewRaw,
            w: usize,
            hgt: usize,
            display: &str,
        ) -> Result<Vec<u8>>;
    }
}

use bridge::{OcctCtx, SubKindRaw, SubShapeRaw};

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

/// `GeometryBackend::display_mesh`.
pub(crate) fn display_mesh(
    ctx: &OcctCtx,
    h: usize,
    deflection: f64,
) -> GeometryResult<DisplayMesh> {
    let raw = bridge::display_mesh(ctx, h, deflection).map_err(err)?;
    let mut points = raw.edge_points.as_chunks::<3>().0.iter().copied();
    let mut around = raw.edge_faces.iter().copied();
    let edges = raw
        .edges
        .iter()
        .map(|e| DisplayEdge {
            curve: curve(e),
            length: e.length,
            points: points.by_ref().take(e.points as usize).collect(),
            faces: around.by_ref().take(e.faces as usize).collect(),
            smooth: e.smooth,
        })
        .collect();
    Ok(DisplayMesh {
        positions: raw.positions.as_chunks::<3>().0.to_vec(),
        normals: raw.normals.as_chunks::<3>().0.to_vec(),
        tris: raw.tris.as_chunks::<3>().0.to_vec(),
        tri_face: raw.tri_face,
        faces: raw.faces.iter().map(face).collect(),
        edges,
    })
}

/// `GeometryBackend::closest_points`.
pub(crate) fn closest_points(
    ctx: &OcctCtx,
    a: SubShape,
    b: SubShape,
) -> GeometryResult<ClosestPoints> {
    let raw = |s: SubShape| {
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
    };
    let found = bridge::closest_points(ctx, &raw(a), &raw(b)).map_err(err)?;
    Ok(ClosestPoints {
        distance: found.distance,
        a: found.a,
        b: found.b,
    })
}

/// `GeometryBackend::render_ids`.
pub(crate) fn render_ids(
    ctx: &OcctCtx,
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
    let rgb =
        bridge::render_ids(ctx, &handles, &colors, &counts, &raw, w, hgt, &display).map_err(err)?;
    if rgb.len() != w * hgt * 3 {
        return Err(GeometryError::new(format!(
            "render_ids: expected {} RGB bytes for {w}x{hgt}, got {}",
            w * hgt * 3,
            rgb.len()
        )));
    }
    Ok(rgb)
}
