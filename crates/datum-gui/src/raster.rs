//! A small CPU software rasterizer with a per-pixel z-buffer. It renders the same
//! scene the window shows into a plain RGB image — so the *live* 3D view is gap-free
//! (a z-buffer, not a painter's-algorithm sort) and a headless `--render` can write
//! the exact same pixels to PNG (via the datum-core encoder) for inspection.

use crate::session::{fit_plan, gap_points, placed_dims, ViewRender};
use datum_core::draw_png::{encode_rgb_png, font_glyph};
use datum_core::geom::{EdgeKind, TriMesh};

type Rgb = (u8, u8, u8);

/// Orbit camera state for the 3D view (yaw/pitch radians, zoom factor).
#[derive(Clone, Copy)]
pub struct Camera {
    pub yaw: f32,
    pub pitch: f32,
    pub zoom: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Camera {
            yaw: 0.7,
            pitch: 0.5,
            zoom: 1.0,
        }
    }
}

/// An RGB pixel buffer (`rgb` is `w*h*3`, row-major top-down).
pub struct Image {
    pub w: u32,
    pub h: u32,
    pub rgb: Vec<u8>,
}

impl Image {
    fn new(w: u32, h: u32, bg: Rgb) -> Self {
        let mut rgb = Vec::with_capacity((w * h * 3) as usize);
        for _ in 0..(w * h) {
            rgb.push(bg.0);
            rgb.push(bg.1);
            rgb.push(bg.2);
        }
        Image { w, h, rgb }
    }

    fn plot(&mut self, x: i64, y: i64, c: Rgb) {
        if x < 0 || y < 0 || x >= self.w as i64 || y >= self.h as i64 {
            return;
        }
        let i = ((y as u32 * self.w + x as u32) * 3) as usize;
        self.rgb[i] = c.0;
        self.rgb[i + 1] = c.1;
        self.rgb[i + 2] = c.2;
    }

    /// A Bresenham line between two real points (rounded to pixels).
    fn line(&mut self, a: (f64, f64), b: (f64, f64), c: Rgb) {
        let (mut x0, mut y0) = (a.0.round() as i64, a.1.round() as i64);
        let (x1, y1) = (b.0.round() as i64, b.1.round() as i64);
        let dx = (x1 - x0).abs();
        let dy = -(y1 - y0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        loop {
            self.plot(x0, y0, c);
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                err += dy;
                x0 += sx;
            }
            if e2 <= dx {
                err += dx;
                y0 += sy;
            }
        }
    }

    /// Draw `text` with the shared 5×7 font, top-left at `(x, y)`, each font pixel an
    /// `s × s` block. The pen advances `(5 + 1) * s` px per char.
    fn text(&mut self, x: i64, y: i64, s: i64, text: &str, c: Rgb) {
        let s = s.max(1);
        let mut pen = x;
        for ch in text.chars() {
            let glyph = font_glyph(ch);
            for (col, &bits) in glyph.iter().enumerate() {
                for r in 0..7i64 {
                    if (bits >> r) & 1 == 1 {
                        for ddy in 0..s {
                            for ddx in 0..s {
                                self.plot(x_col(pen, col, s) + ddx, y + r * s + ddy, c);
                            }
                        }
                    }
                }
            }
            pen += (5 + 1) * s;
        }
    }

    fn text_w(text: &str, s: i64) -> i64 {
        text.chars().count() as i64 * (5 + 1) * s.max(1)
    }

    /// Draw a technical-drawing arrowhead whose tip is at `tip`, pointing AWAY from
    /// `from` (the other end of the dimension line) — the `◄`/`►` in `|◄──►|`.
    fn arrow(&mut self, tip: (f64, f64), from: (f64, f64), size: f64, c: Rgb) {
        let (dx, dy) = (tip.0 - from.0, tip.1 - from.1);
        let n = (dx * dx + dy * dy).sqrt().max(1e-9);
        let (ux, uy) = (dx / n, dy / n); // unit vector pointing outward to the tip
        let a = 0.40_f64; // ~23° barbs
        let (sa, ca) = (a.sin(), a.cos());
        let back = (-ux, -uy);
        let b1 = (back.0 * ca - back.1 * sa, back.0 * sa + back.1 * ca);
        let b2 = (back.0 * ca + back.1 * sa, -back.0 * sa + back.1 * ca);
        self.line(tip, (tip.0 + b1.0 * size, tip.1 + b1.1 * size), c);
        self.line(tip, (tip.0 + b2.0 * size, tip.1 + b2.1 * size), c);
    }
}

fn x_col(pen: i64, col: usize, s: i64) -> i64 {
    pen + col as i64 * s
}

fn rotate(p: [f64; 3], cam: &Camera) -> [f64; 3] {
    let (sy, cy) = ((cam.yaw as f64).sin(), (cam.yaw as f64).cos());
    let x1 = p[0] * cy - p[1] * sy;
    let y1 = p[0] * sy + p[1] * cy;
    let z1 = p[2];
    let (sp, cp) = ((cam.pitch as f64).sin(), (cam.pitch as f64).cos());
    [x1, y1 * cp - z1 * sp, y1 * sp + z1 * cp] // (right, depth, up)
}

/// The pixel budget for the drag/zoom raster tier: while the 3D view is being actively
/// orbited or zoomed it renders under this cap and the `LINEAR` texture bilinear-upscales
/// to the viewport, then a full-res re-raster lands on release.
pub const MAX_DRAG_PX: u64 = 130_000;

/// The SMALLEST integer divisor `d >= 2` such that `(w/d) * (h/d) <= MAX_DRAG_PX` — the
/// drag-tier downscale factor (the mesh renders at `w/d × h/d`). Zero-guarded (a `0`
/// dimension is treated as `1`) and always terminating: once `d` exceeds both `w` and
/// `h` the clamped product is `1 <= MAX_DRAG_PX`. For 950×430 this is `d = 2`.
pub fn drag_divisor(w: u32, h: u32) -> u32 {
    let w = w.max(1) as u64;
    let h = h.max(1) as u64;
    let mut d: u32 = 2;
    loop {
        let px = (w / d as u64).max(1) * (h / d as u64).max(1);
        if px <= MAX_DRAG_PX {
            return d;
        }
        d += 1;
    }
}

/// Render `mesh` with the orbit camera into a gap-free z-buffered image.
pub fn render_mesh(mesh: &TriMesh, cam: &Camera, w: u32, h: u32) -> Image {
    let mut img = Image::new(w, h, (236, 237, 240));
    if mesh.positions.is_empty() || mesh.tris.is_empty() {
        return img;
    }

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
    let radius = (0.5
        * ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt())
    .max(1e-6);
    let scale = (w.min(h) as f64) / (2.4 * radius) * (cam.zoom as f64);
    let (cx, cy) = (w as f64 * 0.5, h as f64 * 0.5);

    // Rotated (right, depth, up) + screen (x, y) per vertex.
    let rot: Vec<[f64; 3]> = mesh
        .positions
        .iter()
        .map(|p| rotate([p[0] - center[0], p[1] - center[1], p[2] - center[2]], cam))
        .collect();
    let scr: Vec<(f64, f64)> = rot
        .iter()
        .map(|r| (cx + r[0] * scale, cy - r[2] * scale))
        .collect();

    let light = {
        let l = [-0.35f64, -0.55, 0.75];
        let n = (l[0] * l[0] + l[1] * l[1] + l[2] * l[2]).sqrt();
        [l[0] / n, l[1] / n, l[2] / n]
    };
    let base = (150.0f64, 162.0, 198.0);

    let mut zbuf = vec![f64::INFINITY; (w * h) as usize];
    let edge = |a: (f64, f64), b: (f64, f64), px: f64, py: f64| {
        (b.0 - a.0) * (py - a.1) - (b.1 - a.1) * (px - a.0)
    };

    for t in &mesh.tris {
        let (i0, i1, i2) = (t[0] as usize, t[1] as usize, t[2] as usize);
        let (a, b, c) = (scr[i0], scr[i1], scr[i2]);
        let area = edge(a, b, c.0, c.1);
        if area.abs() < 1e-9 {
            continue;
        }
        // Flat shade from the rotated face normal (|n·light| so both sides read).
        let (ra, rb, rc) = (rot[i0], rot[i1], rot[i2]);
        let u = [rb[0] - ra[0], rb[1] - ra[1], rb[2] - ra[2]];
        let v = [rc[0] - ra[0], rc[1] - ra[1], rc[2] - ra[2]];
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let nl = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
        let ndl = ((n[0] * light[0] + n[1] * light[1] + n[2] * light[2]) / nl).abs();
        let shade = 0.32 + 0.68 * ndl;
        let col = (
            (base.0 * shade) as u8,
            (base.1 * shade) as u8,
            (base.2 * shade) as u8,
        );
        let (d0, d1, d2) = (ra[1], rb[1], rc[1]); // depth = basis Y (grows away)

        let minx = a.0.min(b.0).min(c.0).floor().max(0.0) as i64;
        let maxx = (a.0.max(b.0).max(c.0).ceil() as i64).min(w as i64 - 1);
        let miny = a.1.min(b.1).min(c.1).floor().max(0.0) as i64;
        let maxy = (a.1.max(b.1).max(c.1).ceil() as i64).min(h as i64 - 1);
        for py in miny..=maxy {
            for px in minx..=maxx {
                let (fx, fy) = (px as f64 + 0.5, py as f64 + 0.5);
                let w0 = edge(b, c, fx, fy) / area;
                let w1 = edge(c, a, fx, fy) / area;
                let w2 = edge(a, b, fx, fy) / area;
                if w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9 {
                    let depth = w0 * d0 + w1 * d1 + w2 * d2;
                    let idx = (py as u32 * w + px as u32) as usize;
                    if depth < zbuf[idx] {
                        zbuf[idx] = depth;
                        img.plot(px, py, col);
                    }
                }
            }
        }
    }
    img
}

/// A page→pixel fit for a 2D plan (decluttered dims + edges), Y-flipped.
struct Fit {
    ox: f64,
    oy: f64,
    scale: f64,
    cx: f64,
    cy: f64,
}
impl Fit {
    fn map(&self, p: (f64, f64)) -> (f64, f64) {
        (
            self.cx + (p.0 - self.ox) * self.scale,
            self.cy - (p.1 - self.oy) * self.scale,
        )
    }
}

/// Render one feature plan: HLR edges + the decluttered, argument-named dimensions.
pub fn render_plan(vr: &ViewRender, w: u32, h: u32) -> Image {
    let mut img = Image::new(w, h, (252, 252, 252));
    let viewport = (w as f64, h as f64);
    let placed = placed_dims(vr, viewport);

    // Fit over the outline edges AND the placed dimension layout, keeping the part
    // prominent (the shared `fit_plan` floors the part on a narrow panel and clips the
    // far-left label column). The SAME fit `placed_dims` iterated its scale against and
    // the live view uses, so the headless PNG and the window map page mm to pixels
    // identically.
    let f = fit_plan(&vr.edges, &placed, viewport);
    let fit = Fit {
        ox: f.ox,
        oy: f.oy,
        scale: f.scale,
        cx: f.cx,
        cy: f.cy,
    };

    // Edges.
    for s in &vr.edges {
        let c = match s.kind {
            EdgeKind::Visible => (40, 40, 40),
            EdgeKind::Hidden => (175, 175, 175),
        };
        img.line(fit.map(s.a), fit.map(s.b), c);
    }

    // Dimensions: witness lines, the dimension line + arrowheads, and the value label —
    // either ON the line (two-segment gap) or decluttered into the leader column (full
    // line + a thin leader to its midpoint). Degenerate dims render as plain note rows.
    let s = 2;
    for d in &placed {
        let tcol = if d.editable {
            (0, 80, 150)
        } else {
            (110, 110, 110)
        };
        let lp = fit.map(d.label);
        let lw = Image::text_w(&d.text, s);
        if d.is_note {
            // Note row: left-anchored `name = value` text, no geometry.
            img.text(
                lp.0.round() as i64,
                lp.1.round() as i64 - 7 * s / 2,
                s,
                &d.text,
                tcol,
            );
            continue;
        }
        let la = fit.map(d.la);
        let lb = fit.map(d.lb);
        // Extension lines from the feature out to the dimension line.
        img.line(fit.map(d.fa), la, (165, 165, 165));
        img.line(fit.map(d.fb), lb, (165, 165, 165));
        let col = if d.editable {
            (0, 110, 190)
        } else {
            (120, 120, 120)
        };
        match d.leader {
            Some(anchor) => {
                // Decluttered: full dimension line + a thin leader from the label's edge
                // out to the line midpoint, so the moved-off value stays unambiguous.
                img.line(la, lb, col);
                let start = (lp.0 + lw as f64 / 2.0 + 3.0, lp.1);
                img.line(start, fit.map(anchor), (150, 150, 150));
            }
            None => {
                // On-line: two segments leaving a gap for the centered label (|◄─  ─►|).
                let (g1, g2) = gap_points(d.la, d.lb, d.label, d.gap_half);
                img.line(la, fit.map(g1), col);
                img.line(fit.map(g2), lb, col);
            }
        }
        img.arrow(la, lb, 7.0, col);
        img.arrow(lb, la, 7.0, col);
        img.text(
            lp.0.round() as i64 - lw / 2,
            lp.1.round() as i64 - 7 * s / 2,
            s,
            &d.text,
            tcol,
        );
    }

    img.text(6, 6, 2, &format!("{:?}", vr.view), (150, 150, 150));
    img
}

/// PNG bytes of the 3D view.
pub fn mesh_png(mesh: &TriMesh, cam: &Camera, w: u32, h: u32) -> Vec<u8> {
    let img = render_mesh(mesh, cam, w, h);
    encode_rgb_png(w, h, &img.rgb)
}

/// PNG bytes of one feature plan.
pub fn plan_png(vr: &ViewRender, w: u32, h: u32) -> Vec<u8> {
    let img = render_plan(vr, w, h);
    encode_rgb_png(w, h, &img.rgb)
}

#[cfg(test)]
mod tests {
    use super::{drag_divisor, MAX_DRAG_PX};

    fn tier_px(w: u32, h: u32, d: u32) -> u64 {
        (w / d).max(1) as u64 * (h / d).max(1) as u64
    }

    #[test]
    fn drag_divisor_hinge_viewport_is_two() {
        // 950×430 ÷2 = 475×215 ≈ 102k px, under the 130k cap.
        assert_eq!(drag_divisor(950, 430), 2);
    }

    #[test]
    fn drag_divisor_always_under_cap_and_at_least_two() {
        for &(w, h) in &[
            (950u32, 430u32),
            (1, 1),
            (0, 0),
            (16, 16),
            (1920, 1080),
            (2000, 2000),
            (4000, 3000),
            (10000, 10000),
        ] {
            let d = drag_divisor(w, h);
            assert!(d >= 2, "d={d} for {w}x{h} must be >= 2");
            assert!(
                tier_px(w, h, d) <= MAX_DRAG_PX,
                "{w}x{h} /{d} = {} px exceeds {MAX_DRAG_PX}",
                tier_px(w, h, d)
            );
        }
    }

    #[test]
    fn drag_divisor_tiny_viewport_still_at_least_two() {
        assert!(drag_divisor(4, 4) >= 2);
        assert!(drag_divisor(1, 1) >= 2);
    }

    #[test]
    fn drag_divisor_huge_viewport_is_minimal() {
        // A viewport far over the cap needs d > 2, and the returned d is the SMALLEST
        // that fits: d-1 must still exceed the cap.
        let (w, h) = (12000u32, 9000u32);
        let d = drag_divisor(w, h);
        assert!(d > 2, "huge viewport should need a divisor > 2, got {d}");
        assert!(tier_px(w, h, d) <= MAX_DRAG_PX);
        assert!(
            tier_px(w, h, d - 1) > MAX_DRAG_PX,
            "d={d} is not minimal — d-1 also fits under the cap"
        );
    }
}
