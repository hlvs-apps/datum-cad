//! Deterministic, dependency-free RASTER PNG export — Pillar 7 Phase 2a (`datum draw … .png`).
//!
//! This is the "the AI must SEE what it built" deliverable: vision models consume RASTER
//! pixels, not SVG/PDF markup. It consumes the ONE shared
//! [`SheetLayout`](crate::draw::SheetLayout) produced by [`crate::draw::Drawing::layout`]
//! (the same placement the SVG and PDF serializers use, so the three formats can never
//! disagree) and hand-rolls a minimal, valid **8-bit grayscale PNG** of black-on-white
//! line art — the four standard views + title block, rasterised with integer Bresenham
//! lines and an embedded 5×7 bitmap font.
//!
//! Determinism is a hard invariant, exactly as in `bom.rs` / `draw.rs` / `draw_pdf.rs`:
//! same layout ⇒ byte-identical PNG. Every f64→pixel conversion goes through ONE rounding
//! rule ([`to_px`], Amendment N5); the raster size is fixed ([`PX_PER_MM`]); the font is a
//! fixed `const` table; the DEFLATE compression is *stored* (uncompressed) blocks, so there
//! is NO compressor nondeterminism; and iteration runs over `Vec`s in fixed order (never a
//! `HashMap`). There are NO timestamps, absolute paths, or RNG ids.
//!
//! Byte-order locks (Amendment N7 — DO NOT swap to little-endian):
//! - A stored DEFLATE block's leading header byte's low bit == the BFINAL flag; this byte
//!   layout (header + LEN(2 LE) + NLEN(2 LE) + raw) is valid ONLY for BTYPE=00 (stored).
//! - The zlib trailer **Adler-32** is written **BIG-endian**.
//! - Each PNG chunk's **CRC-32**, computed over `type + data` (NOT length, NOT the CRC
//!   itself), is written **BIG-endian**, as are the chunk length and the IHDR width/height.
//!
//! Like the rest of the writer layer this is PURE [`crate`] (no OCCT, no I/O, no external
//! crates): it takes the placed layout and returns bytes; the CLI writes the file. NO
//! panic / `unwrap` on any path — every plotted pixel is bounds-guarded (Amendment N1) and
//! every glyph byte is provably in range (Amendment N6).

use crate::draw::{CircleP, LineP, RectP, SheetLayout, HIDDEN_DASH_MM};
use crate::geom::EdgeKind;

/// Pixels per millimetre. The A4-landscape sheet (297×210 mm) rasterises to ≈1188×840 px
/// — crisp enough for a vision model to read view geometry and the title block, small
/// enough that the hand-rolled stored-DEFLATE encode stays cheap.
///
/// Amendment N5: there is exactly ONE f64→int conversion rule in this module, [`to_px`]
/// (`round` then `clamp(0, dim-1)`), used for EVERY endpoint — so `x_mm = 297 → 1188`
/// (one past the last index `w-1 = 1187`) can never land out of bounds.
const PX_PER_MM: u32 = 4;

/// The hidden-edge dash length, in PIXELS — the fixed [`HIDDEN_DASH_MM`] scaled by
/// [`PX_PER_MM`], rounded, at least 1. A dashed line inks one `DASH_PX`-long run, skips
/// the next, and repeats, counted by integer Bresenham step index — fully deterministic.
const DASH_PX: i64 = {
    let px = (HIDDEN_DASH_MM * PX_PER_MM as f64).round() as i64;
    if px < 1 {
        1
    } else {
        px
    }
};

/// The ONE f64→pixel conversion (Amendment N5): scale mm→px, round to the nearest pixel,
/// then clamp into `0..=dim-1`. Returns `i64` so Bresenham runs in `i64` (Amendment N1)
/// and intermediate arithmetic never overflows a `u32`. The clamp keeps every endpoint
/// in-bounds; the inner-loop guard ([`plot`]) still protects interpolated pixels.
fn to_px(mm: f64, dim: u32) -> i64 {
    (mm * PX_PER_MM as f64).round().clamp(0.0, (dim - 1) as f64) as i64
}

/// Render a placed [`SheetLayout`] as a deterministic, dependency-free PNG byte stream of
/// black line art on a white background.
///
/// Two MODES, chosen by whether ANY view carries a SHADED raster (M11 `--color`):
///  - **No raster (the default):** 8-bit **GRAYSCALE** (PNG color_type 0, 1 byte/px) — the
///    output is BYTE-FOR-BYTE the pre-M11 wireframe PNG (a hard regression invariant).
///  - **Any raster:** 8-bit **RGB** (PNG color_type 2, 3 bytes/px) — each shaded view's
///    raster is BLITTED (nearest-neighbour) into its placed sheet rect, then the labels +
///    border + title block are drawn in BLACK on top. A shaded view draws NO wireframe
///    (the raster already carries shaded surfaces + black edges from OCCT).
///
/// The raster is `w = round(sheet_w * PX_PER_MM) × h = round(sheet_h * PX_PER_MM)` px,
/// initialised white. Every [`LineP`]/[`RectP`] edge is black via integer Bresenham; every
/// `TextP` is blitted with the embedded 5×7 font. The buffer is then PNG-encoded
/// (signature + IHDR + IDAT(zlib/stored) + IEND), with the IHDR color_type, the raster
/// size (`w*h*bpp`), and the filtered scanline width (`1 + w*bpp`) all switching on `bpp`.
pub fn render(layout: &SheetLayout) -> Vec<u8> {
    // The raster size, via the same rounding rule used for coordinates (consistency).
    let w = (layout.sheet_w * PX_PER_MM as f64).round().max(1.0) as u32;
    let h = (layout.sheet_h * PX_PER_MM as f64).round().max(1.0) as u32;

    // Colored mode iff any view carries a shaded raster. The no-raster path stays grayscale
    // and byte-identical to the pre-M11 output (regression invariant).
    let color = layout.sections.iter().any(|s| s.shaded.is_some());
    let bpp: usize = if color { 3 } else { 1 };

    // The framebuffer, `bpp` bytes per pixel, row-major, initialised white (255 in every
    // channel — white for both grayscale and RGB).
    let mut buf = vec![255u8; (w as usize) * (h as usize) * bpp];

    // Rasterise every section's geometry. Sections / Vecs iterate in fixed order, so the
    // pixel buffer is a deterministic function of the layout.
    for section in &layout.sections {
        // SHADED view (M11 `--color`): blit the raster into its placed rect INSTEAD of the
        // wireframe lines (the raster already has shaded surfaces + black edges). Only
        // reached in color mode (a grayscale buffer never has a shaded raster).
        if let (Some(raster), Some(placed)) = (&section.shaded, section.placed) {
            blit_raster(&mut buf, w, h, bpp, raster, placed);
        } else {
            for l in &section.lines {
                draw_line(&mut buf, w, h, bpp, l);
            }
        }
        for r in &section.rects {
            // A RectP renders as its FOUR edges (matching the PDF path), each through the
            // same Bresenham line routine — no native rectangle, so the frame is one
            // consistent code path.
            for edge in rect_edges(r) {
                draw_line(&mut buf, w, h, bpp, &edge);
            }
        }
        for c in section.kind.circles() {
            draw_circle(&mut buf, w, h, bpp, c);
        }
        for t in &section.texts {
            draw_text(&mut buf, w, h, bpp, t);
        }
        // Robot-grasp overlay lines (the `datum robot-plan` crosshair + jaw arrows), drawn
        // LAST so they sit on top of the shaded raster / wireframe, in their own RGB color.
        for o in &section.overlay {
            draw_line_color(&mut buf, w, h, bpp, o);
        }
    }

    encode_png(w, h, bpp, &buf)
}

/// Blit a shaded [`RasterImage`](crate::draw::RasterImage) into its placed sheet rect via
/// nearest-neighbour sampling (M11 `--color`). The placed rect `(x, y, w, h)` is in mm
/// (top-left origin, Y-down); it maps to sheet pixels by `× PX_PER_MM`. For each
/// destination pixel in that rect, the source sample is `(dst_frac × raster_dim)`, clamped
/// into the raster — so a raster of any size scales to fill the slot. Every write is
/// bounds-guarded (no OOB), so a rect at the sheet edge simply clips. RGB only (`bpp == 3`,
/// the only mode that has a raster); a degenerate (zero-size) rect or raster is a no-op.
fn blit_raster(
    buf: &mut [u8],
    w: u32,
    h: u32,
    bpp: usize,
    raster: &crate::draw::RasterImage,
    placed: (f64, f64, f64, f64),
) {
    if bpp < 3 || raster.w == 0 || raster.h == 0 {
        return;
    }
    let (rx, ry, rw, rh) = placed;
    // The destination pixel rect on the sheet (the same to_px rule the edges use).
    let dx0 = to_px(rx, w);
    let dy0 = to_px(ry, h);
    let dx1 = to_px(rx + rw, w);
    let dy1 = to_px(ry + rh, h);
    let dw = dx1 - dx0;
    let dh = dy1 - dy0;
    if dw <= 0 || dh <= 0 {
        return;
    }
    for dy in 0..dh {
        // Source row: the destination-row fraction mapped onto the raster height.
        let sy = ((dy * raster.h as i64) / dh).clamp(0, raster.h as i64 - 1);
        for dx in 0..dw {
            let sx = ((dx * raster.w as i64) / dw).clamp(0, raster.w as i64 - 1);
            let src = ((sy * raster.w as i64 + sx) * 3) as usize;
            // The source RGB triple (the raster is provably w*h*3 — checked at carry time).
            if src + 2 >= raster.rgb.len() {
                continue;
            }
            let (px, py) = (dx0 + dx, dy0 + dy);
            if px < 0 || px as u32 >= w || py < 0 || py as u32 >= h {
                continue;
            }
            let base = ((py as u32 * w + px as u32) as usize) * bpp;
            buf[base] = raster.rgb[src];
            buf[base + 1] = raster.rgb[src + 1];
            buf[base + 2] = raster.rgb[src + 2];
        }
    }
}

/// The four edges of a rectangle frame as [`LineP`]s (top, right, bottom, left), in mm,
/// Y-down — identical to the PDF path's decomposition so the two formats agree.
fn rect_edges(r: &RectP) -> [LineP; 4] {
    let (xl, yt, xr, yb) = (r.x, r.y, r.x + r.w, r.y + r.h);
    let w = r.width;
    let k = EdgeKind::Visible; // a frame is always solid
    [
        LineP {
            x1: xl,
            y1: yt,
            x2: xr,
            y2: yt,
            width: w,
            kind: k,
        }, // top
        LineP {
            x1: xr,
            y1: yt,
            x2: xr,
            y2: yb,
            width: w,
            kind: k,
        }, // right
        LineP {
            x1: xr,
            y1: yb,
            x2: xl,
            y2: yb,
            width: w,
            kind: k,
        }, // bottom
        LineP {
            x1: xl,
            y1: yb,
            x2: xl,
            y2: yt,
            width: w,
            kind: k,
        }, // left
    ]
}

/// Plot one BLACK pixel — the SINGLE bounds-guarded write (Amendment N1). EVERY pixel
/// painted (Bresenham steps AND glyph cells) goes through here, so a coordinate at the
/// sheet edge (`x == w`, `y == h`, or a negative interpolation) can never index out of
/// bounds. Silently drops any pixel outside `0..w × 0..h`. Writes black in EVERY channel:
/// one `0` byte in grayscale (`bpp == 1`), three `0` bytes (0,0,0) in RGB (`bpp == 3`).
#[inline]
fn plot(buf: &mut [u8], w: u32, h: u32, bpp: usize, x: i64, y: i64) {
    if x >= 0 && (x as u32) < w && y >= 0 && (y as u32) < h {
        let base = ((y as u32 * w + x as u32) as usize) * bpp;
        for c in 0..bpp {
            buf[base + c] = 0;
        }
    }
}

/// Draw one [`LineP`] black via integer Bresenham in `i64` (Amendment N1). A Visible line
/// is SOLID; a Hidden line is DASHED — same stepper, but a step is inked only on the "on"
/// half of a fixed [`DASH_PX`] on/off cycle, counted by integer step index (deterministic).
/// Endpoints come through the single [`to_px`] conversion (rounded + clamped in-bounds);
/// the inner loop still guards every plotted pixel via [`plot`]. No anti-aliasing — crisp
/// 1px lines are both correct for technical line art and trivially deterministic.
fn draw_line(buf: &mut [u8], w: u32, h: u32, bpp: usize, l: &LineP) {
    let dashed = l.kind == EdgeKind::Hidden;
    bresenham(l, w, h, |step, x, y| {
        // Solid: ink every step. Dashed: ink only the "on" half of the DASH_PX cycle —
        // `(step / DASH_PX) % 2 == 0` is on, the next run is the gap, and so on.
        if !dashed || (step / DASH_PX) % 2 == 0 {
            plot(buf, w, h, bpp, x, y);
        }
    });
}

/// Plot one pixel in an explicit RGB `color` (the robot-grasp overlay). RGB buffers
/// (`bpp == 3`) get the color; a grayscale buffer (`bpp == 1`, no overlay in practice —
/// robot-plan always renders shaded/RGB) falls back to black. Bounds-guarded exactly like
/// [`plot`], so an off-sheet pixel is silently dropped, never an OOB write.
#[inline]
fn plot_color(buf: &mut [u8], w: u32, h: u32, bpp: usize, x: i64, y: i64, color: [u8; 3]) {
    if x >= 0 && (x as u32) < w && y >= 0 && (y as u32) < h {
        let base = ((y as u32 * w + x as u32) as usize) * bpp;
        if bpp == 3 {
            buf[base] = color[0];
            buf[base + 1] = color[1];
            buf[base + 2] = color[2];
        } else {
            for c in 0..bpp {
                buf[base + c] = 0;
            }
        }
    }
}

/// Draw one [`OverlayLine`](crate::draw::OverlayLine) as a SOLID colored Bresenham run —
/// the overlay analogue of [`draw_line`], reusing the same [`bresenham`] stepper (a
/// [`LineP`] of matching endpoints) so the two can never rasterize differently.
fn draw_line_color(buf: &mut [u8], w: u32, h: u32, bpp: usize, o: &crate::draw::OverlayLine) {
    let l = LineP {
        x1: o.x1,
        y1: o.y1,
        x2: o.x2,
        y2: o.y2,
        width: o.width,
        kind: EdgeKind::Visible,
    };
    bresenham(&l, w, h, |_step, x, y| {
        plot_color(buf, w, h, bpp, x, y, o.color);
    });
}

/// March a [`LineP`]'s integer Bresenham steps (all-octant, i64 — Amendment N1) and call
/// `step_fn(step_index, x, y)` at each pixel, `step_index` counting 0, 1, 2, … from the
/// first endpoint. Factoring the stepper lets the solid and dashed paths share ONE
/// rasteriser, so they can never drift apart.
fn bresenham(l: &LineP, w: u32, h: u32, mut step_fn: impl FnMut(i64, i64, i64)) {
    let x0 = to_px(l.x1, w);
    let y0 = to_px(l.y1, h);
    let x1 = to_px(l.x2, w);
    let y1 = to_px(l.y2, h);

    // Standard integer Bresenham (all-octant), run in i64 so the doubled error term and
    // the coordinate deltas never overflow.
    let dx = (x1 - x0).abs();
    let dy = -(y1 - y0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;
    let (mut x, mut y) = (x0, y0);
    let mut step = 0i64;
    loop {
        step_fn(step, x, y);
        if x == x1 && y == y1 {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
        step += 1;
    }
}

/// Ink every pixel whose middle lies on the line of a circle, or in a dot; a thin line is one
/// pixel wide.
fn draw_circle(buf: &mut [u8], w: u32, h: u32, bpp: usize, c: &CircleP) {
    let scale = PX_PER_MM as f64;
    let (cx, cy, r) = (c.x * scale, c.y * scale, c.r * scale);
    let half = c.width.map_or(0.0, |w| (0.5 * w * scale).max(0.5));
    let reach = r + half;
    let from = |middle: f64, dim: u32| (middle - reach).floor().clamp(0.0, dim as f64) as i64;
    let to = |middle: f64, dim: u32| (middle + reach).ceil().clamp(0.0, dim as f64) as i64;
    for y in from(cy, h)..to(cy, h) {
        for x in from(cx, w)..to(cx, w) {
            let (dx, dy) = (x as f64 + 0.5 - cx, y as f64 + 0.5 - cy);
            let off = (dx * dx + dy * dy).sqrt() - r;
            if off <= half && (c.width.is_none() || off > -half) {
                plot(buf, w, h, bpp, x, y);
            }
        }
    }
}

/// Integer pixel scale: the glyph is 7 rows tall, so a `size_mm`-tall cap maps to
/// round(size_mm * PX_PER_MM / 7), at least 1.
fn glyph_scale(size_mm: f64) -> i64 {
    ((size_mm * PX_PER_MM as f64 / 7.0).round() as i64).max(1)
}

/// How far a letter of this size moves the pen, mm.
pub(crate) fn advance(size_mm: f64) -> f64 {
    (6 * glyph_scale(size_mm)) as f64 / PX_PER_MM as f64
}

/// Blit one `TextP` with the embedded 5×7 font (Amendment N6: panic-proof indexing). The
/// `(x, y)` anchor is the LEFT BASELINE (mm); the 7-row glyph is seated ABOVE the baseline
/// (top = `baseline_y - 7*s`). Each char is transliterated to a printable ASCII byte in
/// `0x20..=0x7E` (so the `FONT` index is provably valid — never an OOB panic), drawn at an
/// integer scale `s`, and the pen advances `(5 + 1) * s` px per char.
fn draw_text(buf: &mut [u8], w: u32, h: u32, bpp: usize, t: &crate::draw::TextP) {
    let s = glyph_scale(t.size);

    // The baseline pixel position (single conversion rule), and the glyph-cell top so the
    // 7 rows sit ABOVE the baseline.
    let base_x = to_px(t.x, w);
    let base_y = to_px(t.y, h);
    let top_y = base_y - 7 * s;

    let mut pen_x = base_x;
    for ch in t.content.chars() {
        // Transliterate to a byte provably in 0x20..=0x7E (Amendment N6): the glyphs we
        // actually emit (`×`, em/en dash) map to ASCII look-alikes; any other printable
        // ASCII passes through; everything else becomes '?'. So `b - 0x20` indexes FONT
        // without bounds risk and never panics.
        let b = match ch {
            '\u{00D7}' => b'x',                                  // × → x
            '\u{2014}' | '\u{2013}' => b'-',                     // —/– → -
            c if (0x20..=0x7E).contains(&(c as u32)) => c as u8, // printable ASCII
            _ => b'?',                                           // anything else
        };
        let glyph = FONT[(b - 0x20) as usize];

        // Paint the 5 columns × 7 rows, each font pixel an `s × s` block. Every block
        // pixel is clipped by `plot`'s bounds guard, so a glyph that runs off the sheet
        // edge is simply truncated, never an OOB write.
        for (col, &bits) in glyph.iter().enumerate() {
            for r in 0..7i64 {
                // The FONT packs bit 0 = TOP row (LSB-top), so row `r` is bit `r`. (Reading
                // `6 - r` here flipped every glyph vertically — the upside-down-text bug.)
                if (bits >> r) & 1 == 1 {
                    let px0 = pen_x + col as i64 * s;
                    let py0 = top_y + r * s;
                    for ddy in 0..s {
                        for ddx in 0..s {
                            plot(buf, w, h, bpp, px0 + ddx, py0 + ddy);
                        }
                    }
                }
            }
        }

        // Advance the pen by one glyph cell (5 cols) plus a 1-col gap, scaled.
        pen_x += (5 + 1) * s;
    }
}

/// The 5×7 bitmap glyph for `ch` (each of the 5 columns packs 7 rows in bits 0..=6,
/// bit 0 = the TOP row). Reuses the deterministic [`FONT`] table + the same
/// transliteration `draw_text` uses, so any non-ASCII / out-of-range char maps to a
/// printable glyph and the index is always valid. Exposed so other renderers (the
/// `datum configure` headless rasterizer) draw text with the same font.
pub fn font_glyph(ch: char) -> [u8; 5] {
    let b = match ch {
        '\u{00D7}' => b'x',
        '\u{2014}' | '\u{2013}' => b'-',
        c if (0x20..=0x7E).contains(&(c as u32)) => c as u8,
        _ => b'?',
    };
    FONT[(b - 0x20) as usize]
}

// ---------------------------------------------------------------------------
// PNG encoding (hand-rolled — signature + IHDR + IDAT(zlib/stored DEFLATE) + IEND).
// ---------------------------------------------------------------------------

/// Encode a `w × h` 8-bit buffer as a complete PNG byte stream. `bpp` selects the mode:
/// `1` = GRAYSCALE (color_type 0), `3` = RGB (color_type 2). Layout: signature, IHDR (13
/// bytes), IDAT (a zlib stream of stored DEFLATE blocks over the filtered scanlines), IEND.
/// Every chunk carries a BIG-endian CRC-32 over `type + data`. Only the IHDR color_type
/// and the filtered scanline width (`1 + w*bpp`) depend on `bpp`; the
/// stored-DEFLATE/CRC/Adler machinery is identical, so the grayscale (`bpp == 1`) output is
/// byte-for-byte the pre-M11 encoder.
fn encode_png(w: u32, h: u32, bpp: usize, buf: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    // PNG signature (fixed 8 bytes).
    out.extend_from_slice(&[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]);

    // --- IHDR (13 data bytes) ---
    // width (4 BE), height (4 BE), bit_depth=8, color_type (0 grayscale / 2 RGB),
    // compression=0, filter=0, interlace=0. Width/height are BIG-endian (N7).
    let color_type: u8 = if bpp == 3 { 2 } else { 0 };
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&w.to_be_bytes());
    ihdr.extend_from_slice(&h.to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(color_type); // color type: 0 = grayscale, 2 = RGB
    ihdr.push(0); // compression method: 0 = deflate
    ihdr.push(0); // filter method: 0
    ihdr.push(0); // interlace method: 0 = none
    write_chunk(&mut out, b"IHDR", &ihdr);

    // --- IDAT (zlib stream of the filtered scanlines) ---
    // Build the filtered raster: for each row, a 0x00 filter-type byte then the row's
    // `w*bpp` sample bytes. Total = h*(1 + w*bpp) bytes.
    let row_bytes = w as usize * bpp;
    let mut filtered = Vec::with_capacity((h as usize) * (1 + row_bytes));
    for row in 0..h as usize {
        filtered.push(0); // filter type 0 (None)
        let start = row * row_bytes;
        filtered.extend_from_slice(&buf[start..start + row_bytes]);
    }
    let idat = zlib_stored(&filtered);
    write_chunk(&mut out, b"IDAT", &idat);

    // --- IEND (empty) ---
    write_chunk(&mut out, b"IEND", &[]);

    out
}

/// Encode a raw `w × h` RGB buffer (`w*h*3` bytes, row-major top-down) as a complete PNG
/// byte stream (color_type 2). Used by the SVG serializer to inline a shaded view raster
/// as a base64 `data:image/png` URI — it reuses the exact chunk / stored-DEFLATE / CRC /
/// Adler machinery [`render`] uses, so the embedded PNG is as deterministic as the sheet.
/// A buffer shorter than `w*h*3` is padded white (defensive — the carry already guarantees
/// the length), so this is total and never panics.
pub fn encode_rgb_png(w: u32, h: u32, rgb: &[u8]) -> Vec<u8> {
    let need = (w as usize) * (h as usize) * 3;
    if rgb.len() == need {
        encode_png(w, h, 3, rgb)
    } else {
        let mut buf = vec![255u8; need];
        let n = rgb.len().min(need);
        buf[..n].copy_from_slice(&rgb[..n]);
        encode_png(w, h, 3, &buf)
    }
}

/// Write one PNG chunk: length (4 BE) + type (4 ASCII) + data + CRC-32 (4 BE) over
/// `type + data` (NOT length, NOT the CRC). Length and CRC are BIG-endian (Amendment N7).
fn write_chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    // CRC covers the type bytes followed by the data bytes — never the length field.
    let mut crc_input = Vec::with_capacity(4 + data.len());
    crc_input.extend_from_slice(kind);
    crc_input.extend_from_slice(data);
    out.extend_from_slice(&crc32(&crc_input).to_be_bytes());
}

/// Wrap `data` as a zlib stream of **stored** (uncompressed) DEFLATE blocks:
/// `[0x78, 0x01]` (zlib header: CM=8/CINFO=7, FLEVEL=0/no preset dict) + stored blocks +
/// Adler-32 (BIG-endian, over `data`). Stored blocks dodge all compressor nondeterminism,
/// so the output is byte-stable.
fn zlib_stored(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    // zlib header: 0x78 0x01. (CMF=0x78 → CM=8 deflate, CINFO=7 → 32K window;
    // FLG=0x01 → no preset dict, check bits make 0x7801 a multiple of 31.)
    out.extend_from_slice(&[0x78, 0x01]);

    // Stored DEFLATE blocks. Each block: 1 header byte whose low bit is BFINAL (valid
    // ONLY for BTYPE=00 — N7), then LEN(2 LE) + NLEN(2 LE, the 16-bit ones-complement of
    // LEN) + LEN raw bytes. Split by EXHAUSTION (Amendment N3) into ≤65535-byte chunks,
    // marking exactly the last block BFINAL=1.
    let total = data.len();
    if total == 0 {
        // Amendment N4: an empty raster still needs one final, empty stored block.
        // 0x01 = BFINAL=1/BTYPE=00, LEN=0 (00 00), NLEN=!0 (FF FF).
        out.extend_from_slice(&[0x01, 0x00, 0x00, 0xFF, 0xFF]);
    } else {
        let mut off = 0usize;
        while off < total {
            let n = (total - off).min(65535);
            let is_final = off + n == total;
            // Stored-block header byte: low bit = BFINAL, BTYPE=00. 0x01 final, 0x00 not.
            out.push(if is_final { 0x01 } else { 0x00 });
            let len = n as u16;
            // LEN then NLEN (LE). `!len` is the correct 16-bit ones-complement on a u16
            // (never `!` a usize — that would be a 64-bit complement). N3.
            out.extend_from_slice(&len.to_le_bytes());
            out.extend_from_slice(&(!len).to_le_bytes());
            out.extend_from_slice(&data[off..off + n]);
            off += n;
        }
    }

    // zlib trailer: Adler-32 of `data`, BIG-endian (N7).
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

/// Adler-32 of `data` (zlib trailer). Amendment N2: the modulo MUST be applied INSIDE the
/// loop — over a ~1M-byte raster a deferred-mod accumulator would overflow `u32`. Returns
/// the checksum as `(b << 16) | a`; the caller writes it BIG-endian (N7).
fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65521;
    let (mut a, mut b) = (1u32, 0u32);
    for &x in data {
        a = (a + x as u32) % MOD;
        b = (b + a) % MOD;
    }
    (b << 16) | a
}

/// CRC-32 (ISO-HDLC, polynomial 0xEDB88320 — the PNG/zlib CRC). Computed bit-by-bit (no
/// precomputed table needed; deterministic and a dozen lines). The caller writes it
/// BIG-endian (N7), over `type + data` only.
fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            // Reflected polynomial 0xEDB88320: shift right, XOR the poly when the low bit
            // is set.
            crc = if crc & 1 == 1 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    crc ^ 0xFFFF_FFFF
}

// ---------------------------------------------------------------------------
// The embedded 5×7 ASCII bitmap font, glyphs 0x20..=0x7E (95 glyphs).
//
// Transcribed from the classic public-domain 5×7 "thin"/"font5x7" cell font widely
// shipped with Arduino/Adafruit-GFX-style libraries (released to the public domain). Each
// glyph is 5 columns; each column is a u8 whose 7 low bits are the rows packed LSB-TOP:
// bit 0 = TOP row, bit 6 = bottom row. So `(col >> row) & 1` is the pixel at
// (column, row). Bit 7 is unused (always 0).
//
// FONT[i] is the glyph for byte `0x20 + i`. The table is COMPLETE over 0x20..=0x7E, so the
// transliteration in `draw_text` (which yields a byte in that range) always finds a glyph.
// ---------------------------------------------------------------------------

/// The number of glyphs: ASCII 0x20 (space) through 0x7E (`~`) inclusive = 95.
const N_GLYPHS: usize = 0x7E - 0x20 + 1;

/// 5×7 bitmap font, column-major, 7 rows packed into a u8 (bit 0 = top row). Indexed by
/// `byte - 0x20`. See the module comment for the bit layout.
#[rustfmt::skip]
const FONT: [[u8; 5]; N_GLYPHS] = [
    [0x00, 0x00, 0x00, 0x00, 0x00], // 0x20 ' '
    [0x00, 0x00, 0x5F, 0x00, 0x00], // 0x21 '!'
    [0x00, 0x07, 0x00, 0x07, 0x00], // 0x22 '"'
    [0x14, 0x7F, 0x14, 0x7F, 0x14], // 0x23 '#'
    [0x24, 0x2A, 0x7F, 0x2A, 0x12], // 0x24 '$'
    [0x23, 0x13, 0x08, 0x64, 0x62], // 0x25 '%'
    [0x36, 0x49, 0x55, 0x22, 0x50], // 0x26 '&'
    [0x00, 0x05, 0x03, 0x00, 0x00], // 0x27 '\''
    [0x00, 0x1C, 0x22, 0x41, 0x00], // 0x28 '('
    [0x00, 0x41, 0x22, 0x1C, 0x00], // 0x29 ')'
    [0x14, 0x08, 0x3E, 0x08, 0x14], // 0x2A '*'
    [0x08, 0x08, 0x3E, 0x08, 0x08], // 0x2B '+'
    [0x00, 0x50, 0x30, 0x00, 0x00], // 0x2C ','
    [0x08, 0x08, 0x08, 0x08, 0x08], // 0x2D '-'
    [0x00, 0x60, 0x60, 0x00, 0x00], // 0x2E '.'
    [0x20, 0x10, 0x08, 0x04, 0x02], // 0x2F '/'
    [0x3E, 0x51, 0x49, 0x45, 0x3E], // 0x30 '0'
    [0x00, 0x42, 0x7F, 0x40, 0x00], // 0x31 '1'
    [0x42, 0x61, 0x51, 0x49, 0x46], // 0x32 '2'
    [0x21, 0x41, 0x45, 0x4B, 0x31], // 0x33 '3'
    [0x18, 0x14, 0x12, 0x7F, 0x10], // 0x34 '4'
    [0x27, 0x45, 0x45, 0x45, 0x39], // 0x35 '5'
    [0x3C, 0x4A, 0x49, 0x49, 0x30], // 0x36 '6'
    [0x01, 0x71, 0x09, 0x05, 0x03], // 0x37 '7'
    [0x36, 0x49, 0x49, 0x49, 0x36], // 0x38 '8'
    [0x06, 0x49, 0x49, 0x29, 0x1E], // 0x39 '9'
    [0x00, 0x36, 0x36, 0x00, 0x00], // 0x3A ':'
    [0x00, 0x56, 0x36, 0x00, 0x00], // 0x3B ';'
    [0x08, 0x14, 0x22, 0x41, 0x00], // 0x3C '<'
    [0x14, 0x14, 0x14, 0x14, 0x14], // 0x3D '='
    [0x00, 0x41, 0x22, 0x14, 0x08], // 0x3E '>'
    [0x02, 0x01, 0x51, 0x09, 0x06], // 0x3F '?'
    [0x32, 0x49, 0x79, 0x41, 0x3E], // 0x40 '@'
    [0x7E, 0x11, 0x11, 0x11, 0x7E], // 0x41 'A'
    [0x7F, 0x49, 0x49, 0x49, 0x36], // 0x42 'B'
    [0x3E, 0x41, 0x41, 0x41, 0x22], // 0x43 'C'
    [0x7F, 0x41, 0x41, 0x22, 0x1C], // 0x44 'D'
    [0x7F, 0x49, 0x49, 0x49, 0x41], // 0x45 'E'
    [0x7F, 0x09, 0x09, 0x09, 0x01], // 0x46 'F'
    [0x3E, 0x41, 0x49, 0x49, 0x7A], // 0x47 'G'
    [0x7F, 0x08, 0x08, 0x08, 0x7F], // 0x48 'H'
    [0x00, 0x41, 0x7F, 0x41, 0x00], // 0x49 'I'
    [0x20, 0x40, 0x41, 0x3F, 0x01], // 0x4A 'J'
    [0x7F, 0x08, 0x14, 0x22, 0x41], // 0x4B 'K'
    [0x7F, 0x40, 0x40, 0x40, 0x40], // 0x4C 'L'
    [0x7F, 0x02, 0x0C, 0x02, 0x7F], // 0x4D 'M'
    [0x7F, 0x04, 0x08, 0x10, 0x7F], // 0x4E 'N'
    [0x3E, 0x41, 0x41, 0x41, 0x3E], // 0x4F 'O'
    [0x7F, 0x09, 0x09, 0x09, 0x06], // 0x50 'P'
    [0x3E, 0x41, 0x51, 0x21, 0x5E], // 0x51 'Q'
    [0x7F, 0x09, 0x19, 0x29, 0x46], // 0x52 'R'
    [0x46, 0x49, 0x49, 0x49, 0x31], // 0x53 'S'
    [0x01, 0x01, 0x7F, 0x01, 0x01], // 0x54 'T'
    [0x3F, 0x40, 0x40, 0x40, 0x3F], // 0x55 'U'
    [0x1F, 0x20, 0x40, 0x20, 0x1F], // 0x56 'V'
    [0x3F, 0x40, 0x38, 0x40, 0x3F], // 0x57 'W'
    [0x63, 0x14, 0x08, 0x14, 0x63], // 0x58 'X'
    [0x07, 0x08, 0x70, 0x08, 0x07], // 0x59 'Y'
    [0x61, 0x51, 0x49, 0x45, 0x43], // 0x5A 'Z'
    [0x00, 0x7F, 0x41, 0x41, 0x00], // 0x5B '['
    [0x02, 0x04, 0x08, 0x10, 0x20], // 0x5C '\\'
    [0x00, 0x41, 0x41, 0x7F, 0x00], // 0x5D ']'
    [0x04, 0x02, 0x01, 0x02, 0x04], // 0x5E '^'
    [0x40, 0x40, 0x40, 0x40, 0x40], // 0x5F '_'
    [0x00, 0x01, 0x02, 0x04, 0x00], // 0x60 '`'
    [0x20, 0x54, 0x54, 0x54, 0x78], // 0x61 'a'
    [0x7F, 0x48, 0x44, 0x44, 0x38], // 0x62 'b'
    [0x38, 0x44, 0x44, 0x44, 0x20], // 0x63 'c'
    [0x38, 0x44, 0x44, 0x48, 0x7F], // 0x64 'd'
    [0x38, 0x54, 0x54, 0x54, 0x18], // 0x65 'e'
    [0x08, 0x7E, 0x09, 0x01, 0x02], // 0x66 'f'
    [0x0C, 0x52, 0x52, 0x52, 0x3E], // 0x67 'g'
    [0x7F, 0x08, 0x04, 0x04, 0x78], // 0x68 'h'
    [0x00, 0x44, 0x7D, 0x40, 0x00], // 0x69 'i'
    [0x20, 0x40, 0x44, 0x3D, 0x00], // 0x6A 'j'
    [0x7F, 0x10, 0x28, 0x44, 0x00], // 0x6B 'k'
    [0x00, 0x41, 0x7F, 0x40, 0x00], // 0x6C 'l'
    [0x7C, 0x04, 0x18, 0x04, 0x78], // 0x6D 'm'
    [0x7C, 0x08, 0x04, 0x04, 0x78], // 0x6E 'n'
    [0x38, 0x44, 0x44, 0x44, 0x38], // 0x6F 'o'
    [0x7C, 0x14, 0x14, 0x14, 0x08], // 0x70 'p'
    [0x08, 0x14, 0x14, 0x18, 0x7C], // 0x71 'q'
    [0x7C, 0x08, 0x04, 0x04, 0x08], // 0x72 'r'
    [0x48, 0x54, 0x54, 0x54, 0x20], // 0x73 's'
    [0x04, 0x3F, 0x44, 0x40, 0x20], // 0x74 't'
    [0x3C, 0x40, 0x40, 0x20, 0x7C], // 0x75 'u'
    [0x1C, 0x20, 0x40, 0x20, 0x1C], // 0x76 'v'
    [0x3C, 0x40, 0x30, 0x40, 0x3C], // 0x77 'w'
    [0x44, 0x28, 0x10, 0x28, 0x44], // 0x78 'x'
    [0x0C, 0x50, 0x50, 0x50, 0x3C], // 0x79 'y'
    [0x44, 0x64, 0x54, 0x4C, 0x44], // 0x7A 'z'
    [0x00, 0x08, 0x36, 0x41, 0x00], // 0x7B '{'
    [0x00, 0x00, 0x7F, 0x00, 0x00], // 0x7C '|'
    [0x00, 0x41, 0x36, 0x08, 0x00], // 0x7D '}'
    [0x08, 0x04, 0x08, 0x10, 0x08], // 0x7E '~'
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::draw::{LayoutSection, SectionKind, TextP, ViewDir};

    /// Build a tiny hand-rolled layout: one view with a couple of edges + a title block
    /// with a frame rect and a text row. Enough to exercise lines, rects, and text.
    fn mock_layout() -> SheetLayout {
        let view = LayoutSection {
            kind: SectionKind::View(ViewDir::Front),
            shaded: None,
            placed: None,
            lines: vec![
                LineP {
                    x1: 10.0,
                    y1: 10.0,
                    x2: 50.0,
                    y2: 10.0,
                    width: 0.25,
                    kind: EdgeKind::Visible,
                },
                LineP {
                    x1: 50.0,
                    y1: 10.0,
                    x2: 50.0,
                    y2: 40.0,
                    width: 0.25,
                    kind: EdgeKind::Visible,
                },
            ],
            rects: Vec::new(),
            texts: vec![TextP {
                x: 10.0,
                y: 45.0,
                size: 3.0,
                content: "FRONT".to_string(),
            }],
            overlay: Vec::new(),
        };
        let tb = LayoutSection {
            kind: SectionKind::TitleBlock,
            shaded: None,
            placed: None,
            lines: Vec::new(),
            rects: vec![RectP {
                x: 12.0,
                y: 170.0,
                w: 273.0,
                h: 28.0,
                width: 0.35,
            }],
            texts: vec![TextP {
                x: 15.0,
                y: 175.0,
                size: 3.0,
                content: "overall: 20 × 20 × 20 mm".to_string(),
            }],
            overlay: Vec::new(),
        };
        SheetLayout {
            sheet_w: 297.0,
            sheet_h: 210.0,
            scale: 1.0,
            sections: vec![view, tb],
        }
    }

    /// The expected raster size of the mock (A4 landscape) sheet.
    const EXP_W: u32 = 1188; // round(297 * 4)
    const EXP_H: u32 = 840; //  round(210 * 4)

    /// Read a big-endian u32 from a 4-byte slice (test-only; the encoder uses to_be_bytes).
    fn be_u32(b: &[u8]) -> u32 {
        ((b[0] as u32) << 24) | ((b[1] as u32) << 16) | ((b[2] as u32) << 8) | (b[3] as u32)
    }

    /// Walk the PNG chunk stream after the 8-byte signature, yielding
    /// `(type, data, stored_crc)` per chunk. Panics (test-only) on a malformed stream.
    fn parse_chunks(png: &[u8]) -> Vec<([u8; 4], Vec<u8>, u32)> {
        let mut out = Vec::new();
        let mut i = 8; // skip signature
        while i + 8 <= png.len() {
            let len = be_u32(&png[i..i + 4]) as usize;
            let mut kind = [0u8; 4];
            kind.copy_from_slice(&png[i + 4..i + 8]);
            let data_start = i + 8;
            let data_end = data_start + len;
            let crc = be_u32(&png[data_end..data_end + 4]);
            out.push((kind, png[data_start..data_end].to_vec(), crc));
            i = data_end + 4;
        }
        out
    }

    #[test]
    fn png_has_signature_ihdr_idat_iend_with_expected_size() {
        let png = render(&mock_layout());
        // The fixed 8-byte PNG signature.
        assert_eq!(
            &png[0..8],
            &[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]
        );

        let chunks = parse_chunks(&png);
        // IHDR first, then IDAT, then IEND (in that order).
        assert_eq!(&chunks[0].0, b"IHDR", "IHDR is the first chunk");
        assert!(
            chunks.iter().any(|c| &c.0 == b"IDAT"),
            "an IDAT chunk is present"
        );
        assert_eq!(&chunks.last().unwrap().0, b"IEND", "IEND is the last chunk");

        // Parse the IHDR: width/height BE, then 8/0/0/0/0.
        let ihdr = &chunks[0].1;
        assert_eq!(ihdr.len(), 13, "IHDR has 13 data bytes");
        assert_eq!(be_u32(&ihdr[0..4]), EXP_W, "IHDR width == round(297*4)");
        assert_eq!(be_u32(&ihdr[4..8]), EXP_H, "IHDR height == round(210*4)");
        assert_eq!(ihdr[8], 8, "bit depth 8");
        assert_eq!(ihdr[9], 0, "color type 0 = grayscale");
        assert_eq!(ihdr[10], 0, "compression 0");
        assert_eq!(ihdr[11], 0, "filter 0");
        assert_eq!(ihdr[12], 0, "interlace 0");
    }

    #[test]
    fn every_chunk_crc_recomputes_correctly() {
        // Walk the chunks and recompute the CRC-32 over type+data; it must equal the
        // stored BE CRC. Proves the per-chunk CRC and its big-endian write.
        let png = render(&mock_layout());
        for (kind, data, stored) in parse_chunks(&png) {
            let mut input = Vec::new();
            input.extend_from_slice(&kind);
            input.extend_from_slice(&data);
            assert_eq!(
                crc32(&input),
                stored,
                "chunk {:?} CRC must recompute",
                std::str::from_utf8(&kind).unwrap_or("?"),
            );
        }
    }

    #[test]
    fn idat_zlib_stream_roundtrips_blocks_and_adler() {
        // Parse the IDAT zlib stream by hand (proves N2/N3/N4): strip the 2-byte zlib
        // header and the trailing 4-byte Adler, walk the stored blocks (final block must
        // have BFINAL=1, LEN/NLEN consistent), reassemble the uncompressed data, recompute
        // Adler-32 and compare to the trailer.
        let png = render(&mock_layout());
        let idat: Vec<u8> = parse_chunks(&png)
            .into_iter()
            .find(|c| &c.0 == b"IDAT")
            .map(|c| c.1)
            .expect("IDAT present");

        // zlib header.
        assert_eq!(&idat[0..2], &[0x78, 0x01], "zlib header 78 01");

        // The stored blocks live between the 2-byte header and the 4-byte Adler trailer.
        let body = &idat[2..idat.len() - 4];
        let mut p = 0usize;
        let mut reassembled = Vec::new();
        let mut saw_final = false;
        while p < body.len() {
            let header = body[p];
            p += 1;
            // BTYPE (bits 1-2) must be 00 = stored.
            assert_eq!((header >> 1) & 0x03, 0, "stored block (BTYPE=00)");
            let bfinal = header & 1 == 1;
            let len = u16::from_le_bytes([body[p], body[p + 1]]);
            let nlen = u16::from_le_bytes([body[p + 2], body[p + 3]]);
            assert_eq!(nlen, !len, "NLEN is the ones-complement of LEN");
            p += 4;
            reassembled.extend_from_slice(&body[p..p + len as usize]);
            p += len as usize;
            if bfinal {
                saw_final = true;
                assert_eq!(p, body.len(), "the BFINAL block is the last one");
                break;
            }
        }
        assert!(saw_final, "exactly one BFINAL=1 block was present");

        // The reassembled data is the filtered scanlines: h rows of (1 + w) bytes.
        assert_eq!(
            reassembled.len(),
            (EXP_H as usize) * (1 + EXP_W as usize),
            "reassembled == h*(1+w) filtered bytes",
        );

        // Recompute the Adler-32 and compare to the BE trailer.
        let trailer = be_u32(&idat[idat.len() - 4..]);
        assert_eq!(
            adler32(&reassembled),
            trailer,
            "the zlib Adler-32 trailer recomputes"
        );
    }

    #[test]
    fn render_is_byte_identical_across_runs() {
        // Determinism: same layout ⇒ byte-identical PNG (fixed size, fixed font, stored
        // DEFLATE — no compressor nondeterminism).
        let a = render(&mock_layout());
        let b = render(&mock_layout());
        assert_eq!(a, b, "the PNG must be byte-identical across runs");
    }

    #[test]
    fn lines_and_text_set_black_pixels() {
        // A rendered sheet with geometry must have SOME black (0) pixels (the lines + the
        // title-block frame + the text), not an all-white raster.
        let png = render(&mock_layout());
        let idat: Vec<u8> = parse_chunks(&png)
            .into_iter()
            .find(|c| &c.0 == b"IDAT")
            .map(|c| c.1)
            .unwrap();
        // Reassemble the filtered scanlines and count black pixels (skip the per-row
        // filter byte — it is 0x00 too, but counting it would be wrong, so we mask rows).
        let body = &idat[2..idat.len() - 4];
        let mut p = 0usize;
        let mut data = Vec::new();
        while p < body.len() {
            let bfinal = body[p] & 1 == 1;
            let len = u16::from_le_bytes([body[p + 1], body[p + 2]]) as usize;
            p += 5;
            data.extend_from_slice(&body[p..p + len]);
            p += len;
            if bfinal {
                break;
            }
        }
        // Count black PIXEL bytes (exclude the leading filter byte of each row).
        let mut black = 0usize;
        for row in 0..EXP_H as usize {
            let start = row * (1 + EXP_W as usize) + 1;
            for &b in &data[start..start + EXP_W as usize] {
                if b == 0 {
                    black += 1;
                }
            }
        }
        assert!(black > 0, "the rendered line art set some black pixels");
    }

    #[test]
    fn font_blits_unicode_without_panic_and_inks_pixels() {
        // Amendment N6: a TextP carrying multibyte chars (`×`, `—`, `é`) and ASCII must
        // blit without panic and set some black pixels.
        let layout = SheetLayout {
            sheet_w: 297.0,
            sheet_h: 210.0,
            scale: 1.0,
            sections: vec![LayoutSection {
                kind: SectionKind::TitleBlock,
                shaded: None,
                placed: None,
                lines: Vec::new(),
                rects: Vec::new(),
                texts: vec![TextP {
                    x: 20.0,
                    y: 100.0,
                    size: 5.0,
                    content: "AB 12 × — é".to_string(),
                }],
                overlay: Vec::new(),
            }],
        };
        let png = render(&layout); // must not panic
        assert_eq!(
            &png[0..8],
            &[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]
        );

        // The blitted glyphs must have inked some pixels.
        let idat: Vec<u8> = parse_chunks(&png)
            .into_iter()
            .find(|c| &c.0 == b"IDAT")
            .map(|c| c.1)
            .unwrap();
        let body = &idat[2..idat.len() - 4];
        let mut p = 0usize;
        let mut data = Vec::new();
        loop {
            let bfinal = body[p] & 1 == 1;
            let len = u16::from_le_bytes([body[p + 1], body[p + 2]]) as usize;
            p += 5;
            data.extend_from_slice(&body[p..p + len]);
            p += len;
            if bfinal {
                break;
            }
        }
        let black = data.iter().filter(|&&b| b == 0).count();
        // Subtract the h filter bytes (all 0x00) to be sure the ink, not the filter, is
        // what we counted.
        assert!(black > EXP_H as usize, "the font blit inked real pixels");
    }

    /// Decode a rendered PNG back to a `(w, h, pixels)` grayscale buffer (test-only),
    /// stripping the per-row filter byte. Reuses the stored-DEFLATE block walk the other
    /// tests use, so a pixel can be read at `pixels[y * w + x]`.
    fn decode_pixels(png: &[u8]) -> (usize, usize, Vec<u8>) {
        let chunks = parse_chunks(png);
        let ihdr = &chunks[0].1;
        let w = be_u32(&ihdr[0..4]) as usize;
        let h = be_u32(&ihdr[4..8]) as usize;
        let idat: Vec<u8> = chunks
            .into_iter()
            .find(|c| &c.0 == b"IDAT")
            .map(|c| c.1)
            .expect("IDAT present");
        let body = &idat[2..idat.len() - 4];
        let mut p = 0usize;
        let mut filtered = Vec::new();
        loop {
            let bfinal = body[p] & 1 == 1;
            let len = u16::from_le_bytes([body[p + 1], body[p + 2]]) as usize;
            p += 5;
            filtered.extend_from_slice(&body[p..p + len]);
            p += len;
            if bfinal {
                break;
            }
        }
        // Strip the leading filter byte (0x00) of each row.
        let mut pixels = Vec::with_capacity(w * h);
        for row in 0..h {
            let start = row * (1 + w) + 1;
            pixels.extend_from_slice(&filtered[start..start + w]);
        }
        (w, h, pixels)
    }

    #[test]
    fn font_blits_upright_not_vertically_flipped() {
        // Blit a single asymmetric glyph and prove the TOP row and BOTTOM row are inked as
        // the FONT bytes dictate (a vertical flip would swap them and fail).
        //
        // 'L' = FONT[0x4C - 0x20] = [0x7F, 0x40, 0x40, 0x40, 0x40]:
        //   column 0 = 0x7F = 0b0111_1111 → bits 0..=6 all set → ALL 7 rows inked (the stem)
        //   columns 1..=4 = 0x40 = 0b0100_0000 → only bit 6 set → only row 6 (BOTTOM) inked
        // So upright, the TOP row inks ONLY column 0, and the BOTTOM row inks ALL 5 columns
        // (the foot). The rightmost column (col 4) is therefore EMPTY at the top and INKED
        // at the bottom — a flip would invert exactly that.
        let size = 7.0; // 7mm cap → integer scale s = round(7*4/7) = 4 px/cell
        let layout = SheetLayout {
            sheet_w: 297.0,
            sheet_h: 210.0,
            scale: 1.0,
            sections: vec![LayoutSection {
                kind: SectionKind::TitleBlock,
                shaded: None,
                placed: None,
                lines: Vec::new(),
                rects: Vec::new(),
                texts: vec![TextP {
                    x: 20.0,
                    y: 100.0,
                    size,
                    content: "L".to_string(),
                }],
                overlay: Vec::new(),
            }],
        };
        let (w, _h, px) = decode_pixels(&render(&layout));

        // Recompute the glyph geometry exactly as draw_text does.
        let s = ((size * PX_PER_MM as f64 / 7.0).round() as i64).max(1); // = 4
        let base_x = (20.0_f64 * PX_PER_MM as f64).round() as i64;
        let base_y = (100.0_f64 * PX_PER_MM as f64).round() as i64;
        let top_y = base_y - 7 * s;

        // A reader for the top-left pixel of glyph cell (col, row).
        let cell = |col: i64, row: i64| -> u8 {
            let x = (base_x + col * s) as usize;
            let y = (top_y + row * s) as usize;
            px[y * w + x]
        };
        // Confirm the glyph bytes are what we assert against (guard against table drift).
        assert_eq!(FONT[(b'L' - 0x20) as usize], [0x7F, 0x40, 0x40, 0x40, 0x40]);

        // TOP row (row 0): column 0 inked (stem), column 4 EMPTY.
        assert_eq!(cell(0, 0), 0, "'L' top-left (stem) is inked");
        assert_eq!(
            cell(4, 0),
            255,
            "'L' top-right is empty (white) — not flipped"
        );
        // BOTTOM row (row 6): column 4 inked (the foot). A vertical flip would have put the
        // foot at the top, failing the two asserts above; this pins it the right way up.
        assert_eq!(cell(4, 6), 0, "'L' bottom-right (foot) is inked");
    }

    #[test]
    fn hidden_line_is_dashed_visible_line_is_solid() {
        // A long horizontal HIDDEN line must ink a GAPPED run (some on, some off pixels
        // along its span); the SAME geometry as a VISIBLE line inks a CONTIGUOUS run.
        let mk = |kind| SheetLayout {
            sheet_w: 297.0,
            sheet_h: 210.0,
            scale: 1.0,
            sections: vec![LayoutSection {
                kind: SectionKind::View(ViewDir::Front),
                shaded: None,
                placed: None,
                lines: vec![LineP {
                    x1: 10.0,
                    y1: 10.0,
                    x2: 50.0,
                    y2: 10.0,
                    width: 0.25,
                    kind,
                }],
                rects: Vec::new(),
                texts: Vec::new(),
                overlay: Vec::new(),
            }],
        };

        // The line lives on row y = round(10*4) = 40, spanning x = 40..=200.
        let (xa, xb, yrow) = (40usize, 200usize, 40usize);

        // Visible: every pixel across the span is inked (contiguous run, no gaps).
        let (w, _h, vis) = decode_pixels(&render(&mk(EdgeKind::Visible)));
        let row_vis: Vec<u8> = (xa..=xb).map(|x| vis[yrow * w + x]).collect();
        assert!(
            row_vis.iter().all(|&b| b == 0),
            "a visible line is a solid contiguous run"
        );

        // Hidden: the span has BOTH inked and white pixels (a broken/gapped run).
        let (w2, _h2, hid) = decode_pixels(&render(&mk(EdgeKind::Hidden)));
        let row_hid: Vec<u8> = (xa..=xb).map(|x| hid[yrow * w2 + x]).collect();
        let on = row_hid.iter().filter(|&&b| b == 0).count();
        let off = row_hid.iter().filter(|&&b| b == 255).count();
        assert!(on > 0, "a dashed line inks some pixels");
        assert!(
            off > 0,
            "a dashed line leaves GAPS (some white pixels along the span)"
        );
    }

    #[test]
    fn adler32_all_ff_real_size_matches_known_value() {
        // Amendment N2 sanity: Adler-32 over an all-0xFF buffer the size of the real
        // filtered raster (h*(1+w) bytes) is 0x32570e5a. A deferred-mod accumulator would
        // overflow and give a different value — this pins the inside-the-loop mod.
        let total = (EXP_H as usize) * (1 + EXP_W as usize);
        let data = vec![0xFFu8; total];
        assert_eq!(
            adler32(&data),
            0x3257_0e5a,
            "all-0xFF real-size Adler == 0x32570e5a"
        );
    }

    #[test]
    fn adler32_empty_is_one() {
        // Amendment N4: the Adler of an empty buffer is 0x00000001.
        assert_eq!(adler32(&[]), 1);
    }

    #[test]
    fn empty_raster_emits_one_final_empty_block() {
        // Amendment N3/N4: zlib_stored over empty data emits exactly one final, empty
        // stored block then the Adler(=1) trailer.
        let z = zlib_stored(&[]);
        assert_eq!(
            z,
            vec![0x78, 0x01, 0x01, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x01]
        );
    }

    #[test]
    fn crc32_known_value() {
        // The IEND chunk's CRC is a well-known constant (CRC-32 of the bytes "IEND" with
        // no data) = 0xAE426082 — a fixed check on the CRC implementation.
        assert_eq!(crc32(b"IEND"), 0xAE42_6082);
    }

    #[test]
    fn render_png_via_drawing_smoke() {
        // Drawing::render_png round-trip: build a Drawing through the public layout, render
        // a PNG, and confirm the magic signature + non-empty bytes. Uses a hand-built
        // SheetLayout passed through render (the Drawing-level smoke lives in draw.rs's
        // MockBackend test); here we exercise the module entry point directly.
        let png = render(&mock_layout());
        assert!(!png.is_empty());
        assert_eq!(
            &png[0..8],
            &[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]
        );
    }

    // --- M11 `--color` shaded-raster (RGB) tests ---

    /// The mock layout PLUS a SHADED raster on the view section, to drive the RGB blit path.
    /// The raster is a solid 0xE06666 fill at a known placed rect so a sheet pixel inside it
    /// is a checkable, predictable color.
    fn shaded_mock_layout() -> SheetLayout {
        let mut layout = mock_layout();
        // An 8×8 solid-color raster placed at the view's rect (10,10)→(40,40) mm.
        let raster = crate::draw::RasterImage {
            w: 8,
            h: 8,
            rgb: [0xE0, 0x66, 0x66].repeat(8 * 8),
        };
        layout.sections[0].shaded = Some(raster);
        layout.sections[0].placed = Some((10.0, 10.0, 30.0, 30.0));
        layout
    }

    /// Decode a rendered RGB PNG back to `(w, h, pixels)` where `pixels[(y*w+x)*3 + c]` is
    /// channel `c` (test-only). Reuses the stored-DEFLATE walk; strips the 1-byte filter of
    /// each `w*3`-byte row.
    fn decode_rgb(png: &[u8]) -> (usize, usize, Vec<u8>) {
        let chunks = parse_chunks(png);
        let ihdr = &chunks[0].1;
        let w = be_u32(&ihdr[0..4]) as usize;
        let h = be_u32(&ihdr[4..8]) as usize;
        let idat: Vec<u8> = chunks
            .into_iter()
            .find(|c| &c.0 == b"IDAT")
            .map(|c| c.1)
            .expect("IDAT present");
        let body = &idat[2..idat.len() - 4];
        let mut p = 0usize;
        let mut filtered = Vec::new();
        loop {
            let bfinal = body[p] & 1 == 1;
            let len = u16::from_le_bytes([body[p + 1], body[p + 2]]) as usize;
            p += 5;
            filtered.extend_from_slice(&body[p..p + len]);
            p += len;
            if bfinal {
                break;
            }
        }
        let row_bytes = w * 3;
        let mut pixels = Vec::with_capacity(row_bytes * h);
        for row in 0..h {
            let start = row * (1 + row_bytes) + 1;
            pixels.extend_from_slice(&filtered[start..start + row_bytes]);
        }
        (w, h, pixels)
    }

    #[test]
    fn no_raster_stays_grayscale_color_type_0() {
        // The no-color path: IHDR color_type byte is 0 (grayscale), the pre-M11 default.
        let png = render(&mock_layout());
        let chunks = parse_chunks(&png);
        assert_eq!(chunks[0].1[9], 0, "no raster ⇒ color_type 0 (grayscale)");
    }

    #[test]
    fn shaded_view_switches_to_rgb_and_blits_the_raster() {
        // With a shaded raster present: IHDR color_type is 2 (RGB), and a pixel inside the
        // placed rect is the blitted raster color (0xE06666) — proving the blit ran.
        let png = render(&shaded_mock_layout());
        let chunks = parse_chunks(&png);
        assert_eq!(chunks[0].1[9], 2, "a shaded raster ⇒ color_type 2 (RGB)");

        let (w, _h, px) = decode_rgb(&png);
        // A pixel well inside the placed rect (mm (25,25) → px (100,100)).
        let (x, y) = (100usize, 100usize);
        let base = (y * w + x) * 3;
        assert_eq!(
            (px[base], px[base + 1], px[base + 2]),
            (0xE0, 0x66, 0x66),
            "the placed rect is filled with the blitted raster color 0xE06666",
        );
    }

    #[test]
    fn rgb_render_is_byte_identical_across_runs() {
        // Determinism in color mode: two renders of the same shaded layout are identical
        // (the blit + encode are pure functions of the layout).
        let a = render(&shaded_mock_layout());
        let b = render(&shaded_mock_layout());
        assert_eq!(a, b, "the shaded PNG must be byte-identical across runs");
    }

    #[test]
    fn shaded_view_draws_no_wireframe_but_keeps_labels_and_border() {
        // A shaded view draws the raster INSTEAD of its lines; the title-block frame +
        // labels still render in black on top. Confirm the title-block frame's BLACK pixels
        // are present (the border draws over white outside the raster).
        let png = render(&shaded_mock_layout());
        let (w, _h, px) = decode_rgb(&png);
        // The title-block frame's top edge: y = round(170*4) = 680, x inside the strip.
        let (x, y) = (200usize, 680usize);
        let base = (y * w + x) * 3;
        assert_eq!(
            (px[base], px[base + 1], px[base + 2]),
            (0, 0, 0),
            "the title-block frame still draws black over the sheet",
        );
    }

    #[test]
    fn blit_is_bounds_clamped_for_an_oversize_rect() {
        // A placed rect that runs off the sheet must not panic and must clip cleanly: a
        // raster placed near the bottom-right edge blits without OOB.
        let mut layout = mock_layout();
        layout.sections[0].shaded = Some(crate::draw::RasterImage {
            w: 4,
            h: 4,
            rgb: [0x10, 0x20, 0x30].repeat(16),
        });
        // A rect partly off the right/bottom sheet edge (sheet is 297×210 mm).
        layout.sections[0].placed = Some((290.0, 205.0, 40.0, 40.0));
        let png = render(&layout); // must not panic
        assert_eq!(
            &png[0..8],
            &[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]
        );
    }

    #[test]
    fn encode_rgb_png_is_a_valid_png_of_the_given_size() {
        // The pub(crate) RGB encoder used by the SVG path: a 2×2 RGB buffer encodes to a
        // valid color_type-2 PNG with the right IHDR dimensions.
        let rgb = vec![
            0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF,
        ];
        let png = encode_rgb_png(2, 2, &rgb);
        assert_eq!(
            &png[0..8],
            &[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]
        );
        let chunks = parse_chunks(&png);
        let ihdr = &chunks[0].1;
        assert_eq!(be_u32(&ihdr[0..4]), 2, "IHDR width");
        assert_eq!(be_u32(&ihdr[4..8]), 2, "IHDR height");
        assert_eq!(ihdr[9], 2, "color type 2 (RGB)");
    }
}
