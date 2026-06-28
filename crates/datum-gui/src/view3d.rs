//! CPU orbit-render of a [`TriMesh`] with egui's `Painter` (no GPU engine). Triangles
//! are rotated by the orbit camera, orthographically projected, painter's-algorithm
//! depth-sorted, and flat-shaded — enough to read the part as a solid you can spin.

use datum_core::geom::TriMesh;
use egui::{Color32, Painter, Pos2, Rect, Shape, Stroke};

/// Orbit camera state for the 3D viewport.
#[derive(Clone, Copy)]
pub struct Camera {
    pub yaw: f32,
    pub pitch: f32,
    pub zoom: f32,
}

impl Default for Camera {
    fn default() -> Self {
        // A three-quarter view, like the reference Rhino screenshots.
        Camera {
            yaw: 0.7,
            pitch: 0.5,
            zoom: 1.0,
        }
    }
}

/// Rotate `p` (already centered) by the orbit camera into screen basis
/// `(right, depth, up)`: yaw about the model's +Z, then pitch about screen-X.
fn rotate(p: [f64; 3], cam: &Camera) -> [f64; 3] {
    let (sy, cy) = ((cam.yaw as f64).sin(), (cam.yaw as f64).cos());
    let x1 = p[0] * cy - p[1] * sy;
    let y1 = p[0] * sy + p[1] * cy;
    let z1 = p[2];
    let (sp, cp) = ((cam.pitch as f64).sin(), (cam.pitch as f64).cos());
    let right = x1;
    let depth = y1 * cp - z1 * sp;
    let up = y1 * sp + z1 * cp;
    [right, depth, up]
}

/// Paint `mesh` into `rect` with the orbit `cam`. Auto-fits the mesh bounding sphere.
pub fn paint_mesh(painter: &Painter, rect: Rect, mesh: &TriMesh, cam: &Camera) {
    painter.rect_filled(rect, 4.0, Color32::from_gray(238));
    if mesh.positions.is_empty() || mesh.tris.is_empty() {
        return;
    }

    // Bounding box center + radius for auto-fit.
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in &mesh.positions {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let center = [
        (lo[0] + hi[0]) * 0.5,
        (lo[1] + hi[1]) * 0.5,
        (lo[2] + hi[2]) * 0.5,
    ];
    let radius = {
        let dx = hi[0] - lo[0];
        let dy = hi[1] - lo[1];
        let dz = hi[2] - lo[2];
        (0.5 * (dx * dx + dy * dy + dz * dz).sqrt()).max(1e-6)
    };

    let scale = (rect.width().min(rect.height()) as f64) / (2.4 * radius) * (cam.zoom as f64);
    let cx = rect.center().x as f64;
    let cy = rect.center().y as f64;

    // Pre-rotate every vertex once.
    let rotated: Vec<[f64; 3]> = mesh
        .positions
        .iter()
        .map(|p| rotate([p[0] - center[0], p[1] - center[1], p[2] - center[2]], cam))
        .collect();
    let screen = |v: &[f64; 3]| Pos2::new((cx + v[0] * scale) as f32, (cy - v[2] * scale) as f32);

    // A fixed light in screen basis (right, depth, up): up-left, slightly toward us.
    let light = {
        let l: [f64; 3] = [-0.35, -0.55, 0.75];
        let n = (l[0] * l[0] + l[1] * l[1] + l[2] * l[2]).sqrt();
        [l[0] / n, l[1] / n, l[2] / n]
    };

    // Sort triangles far → near (painter's algorithm). `depth` (basis Y) grows AWAY.
    let mut order: Vec<usize> = (0..mesh.tris.len()).collect();
    let tri_depth = |t: &[u32; 3]| {
        (rotated[t[0] as usize][1] + rotated[t[1] as usize][1] + rotated[t[2] as usize][1]) / 3.0
    };
    order.sort_by(|&i, &j| {
        tri_depth(&mesh.tris[j])
            .partial_cmp(&tri_depth(&mesh.tris[i]))
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    for &ti in &order {
        let t = mesh.tris[ti];
        let (a, b, c) = (
            &rotated[t[0] as usize],
            &rotated[t[1] as usize],
            &rotated[t[2] as usize],
        );
        // Face normal in screen basis; shade by |n·light| so back/front both read.
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let n = [
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        ];
        let nl = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
        let ndl = ((n[0] * light[0] + n[1] * light[1] + n[2] * light[2]) / nl).abs();
        let shade = 0.30 + 0.70 * ndl;
        let g = (shade * 205.0) as u8;
        let fill = Color32::from_rgb((g as f32 * 0.78) as u8, (g as f32 * 0.82) as u8, g);
        painter.add(Shape::convex_polygon(
            vec![screen(a), screen(b), screen(c)],
            fill,
            Stroke::NONE,
        ));
    }
}
