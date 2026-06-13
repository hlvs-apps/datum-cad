//! Deterministic, dependency-free VECTOR PDF export — Pillar 1 Phase 2a (`datum draw … .pdf`).
//!
//! This is the literal "vector PDF drawing" deliverable. It consumes the ONE shared
//! [`SheetLayout`](crate::draw::SheetLayout) produced by [`crate::draw::Drawing::layout`]
//! (the same placement the SVG and PNG serializers use, so the three formats can never
//! disagree) and hand-rolls a minimal, valid **PDF 1.4** — A4 landscape, base-14
//! Helvetica text, the four standard views + title block as vector line art.
//!
//! Determinism is a hard invariant, exactly as in `bom.rs` / `draw.rs`: same layout ⇒
//! byte-identical PDF. There are NO timestamps (`/CreationDate`, `/ModDate` are omitted),
//! NO `/ID` with random bytes, a FIXED object order, every float printed via
//! [`crate::ir::format_value`], and iteration runs over `Vec`s in fixed order (never a
//! `HashMap`). The validity/determinism crux is the cross-reference table: every byte
//! OFFSET is computed from the actual bytes written, so a reader can seek to each object.
//!
//! Like the rest of the writer layer this is PURE [`crate`] (no OCCT, no I/O, no external
//! crates): it takes the placed layout and returns bytes; the CLI writes the file.

use crate::draw::{FillP, LineP, RectP, SheetLayout, TextP, HIDDEN_DASH_MM};
use crate::geom::EdgeKind;
use crate::ir::format_value;

/// Points per millimetre: PDF's user space is 1/72 inch, and 1 inch = 25.4 mm, so a mm is
/// `72/25.4` pt. Every layout coordinate scales by this into PDF user space.
const K: f64 = 72.0 / 25.4;

/// Render a placed [`SheetLayout`] as a deterministic, dependency-free PDF 1.4 byte
/// stream.
///
/// Coordinate frame: the layout is top-left origin, Y-DOWN (mm); PDF user space is
/// bottom-left origin, Y-UP (pt). So `x_pt = x_mm * K` and `y_pt = (sheet_h - y_mm) * K`
/// — the Y-flip is applied PER ENDPOINT (never to a width). The page MediaBox is
/// `[0 0 W_pt H_pt]`.
///
/// Objects are emitted in fixed order: `1` Catalog, `2` Pages, `3` Page, `4` the content
/// stream, `5` the Helvetica font. The cross-reference table records each object's exact
/// start byte offset so the file is a valid, seekable PDF.
pub fn render(layout: &SheetLayout) -> Vec<u8> {
    let w_pt = layout.sheet_w * K;
    let h_pt = layout.sheet_h * K;

    // --- Build the content stream first: we need its exact byte length for /Length. ---
    let content = build_content_stream(layout);

    // The five object bodies (the bytes BETWEEN `N 0 obj\n` and `\nendobj`). MediaBox and
    // the content stream are the only data-dependent dicts; the rest are fixed.
    let obj1 = b"<< /Type /Catalog /Pages 2 0 R >>".to_vec();
    let obj2 = b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>".to_vec();
    let obj3 = format!(
        "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {} {}] \
/Resources << /Font << /F1 5 0 R >> >> /Contents 4 0 R >>",
        format_value(w_pt),
        format_value(h_pt),
    )
    .into_bytes();
    // Object 4 wraps the content stream. /Length is the EXACT byte count between the
    // `stream\n` introducer and the `\nendstream` terminator (i.e. content.len()).
    let mut obj4 = format!("<< /Length {} >>\nstream\n", content.len()).into_bytes();
    obj4.extend_from_slice(&content);
    obj4.extend_from_slice(b"\nendstream");
    let obj5 =
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>"
            .to_vec();

    let objects: [&[u8]; 5] = [&obj1, &obj2, &obj3, &obj4, &obj5];

    // --- Assemble the body, recording each object's start offset. ---
    // The header is `%PDF-1.4\n` (9 bytes) then the binary-comment line `%\xE2\xE3\xCF\xD3\n`
    // (6 bytes) — required so tools treat the file as binary. Offsets count from byte 0,
    // INCLUDING these 15 header bytes (the determinism crux: every offset is exact).
    let mut out: Vec<u8> = Vec::new();
    out.extend_from_slice(b"%PDF-1.4\n");
    out.extend_from_slice(b"%\xE2\xE3\xCF\xD3\n");

    // `offsets[i]` is the byte offset of object `i+1`'s leading `N 0 obj` from file start.
    let mut offsets: [usize; 5] = [0; 5];
    for (i, body) in objects.iter().enumerate() {
        offsets[i] = out.len();
        // `N 0 obj\n<body>\nendobj\n` — N is 1-based.
        out.extend_from_slice(format!("{} 0 obj\n", i + 1).as_bytes());
        out.extend_from_slice(body);
        out.extend_from_slice(b"\nendobj\n");
    }

    // --- Cross-reference table. ---
    // `xref_off` is the byte offset of the `xref` keyword; `startxref` points here.
    let xref_off = out.len();
    out.extend_from_slice(b"xref\n");
    // Subsection header: 6 entries, object 0 first.
    out.extend_from_slice(b"0 6\n");
    // Object 0 is the free-list head. This entry is EXACTLY 20 bytes:
    // "0000000000 65535 f \n" — 10 + 1 + 5 + 1 + 1 + 1 + 1 = 20 (note the trailing space
    // BEFORE the newline; a fixed-width 20-byte record is mandatory so a reader can index
    // entry N at `xref_start + header_len + N*20`).
    out.extend_from_slice(b"0000000000 65535 f \n");
    for &off in &offsets {
        // Each in-use entry is ALSO exactly 20 bytes: 10-digit zero-padded offset, a space,
        // "00000" (generation), a space, "n", a space, a newline. format! with {:010}
        // guarantees the 10-digit field; the rest are literals, so the record is 20 bytes.
        let entry = format!("{off:010} 00000 n \n");
        debug_assert_eq!(entry.len(), 20, "xref entry must be exactly 20 bytes");
        out.extend_from_slice(entry.as_bytes());
    }

    // --- Trailer. ---
    // No /CreationDate, no /ID, no timestamps — determinism. /Size is the object count
    // including object 0 (so 6). /Root points at the Catalog.
    out.extend_from_slice(b"trailer\n<< /Size 6 /Root 1 0 R >>\nstartxref\n");
    out.extend_from_slice(format!("{xref_off}\n").as_bytes());
    out.extend_from_slice(b"%%EOF\n");

    out
}

/// Build the page content stream (the drawing operators), wrapped in a `q … Q` graphics
/// state save/restore. Every LineP and every RectP edge becomes a stroked path; every
/// TextP becomes a `BT … ET` text-show. Coordinates flip Y per endpoint into PDF user
/// space. Numbers print via [`format_value`] (stable, never exponent notation).
///
/// The stream is built as a `Vec<u8>`, NOT a `String` — TextP content is WinAnsi-encoded
/// to raw bytes (e.g. `×` → 0xD7, `—` → 0x97) that are NOT valid UTF-8, so they must be
/// pushed as bytes. (Pushing a byte as a `char` into a `String` would re-encode it to
/// multibyte UTF-8 and corrupt the PDF — the Amendment-P1 trap.)
fn build_content_stream(layout: &SheetLayout) -> Vec<u8> {
    let mut s: Vec<u8> = Vec::new();
    s.extend_from_slice(b"q\n");

    for section in &layout.sections {
        // Colored surface fills FIRST (M11 `--color`, painter's order back-to-front), so
        // the strokes below draw on top. Empty when colors are off ⇒ no fill ops emitted
        // ⇒ byte-for-byte the wireframe-only PDF.
        for f in &section.fills {
            emit_fill(&mut s, layout.sheet_h, f);
        }
        // Emit all SOLID strokes first (visible edges + every rect-frame edge), then —
        // after ONE dash-pattern set — all HIDDEN strokes, then reset to solid. Grouping
        // by kind avoids per-line dash toggling and keeps the stream deterministic.
        for l in section.lines.iter().filter(|l| l.kind == EdgeKind::Visible) {
            emit_line(&mut s, layout.sheet_h, l);
        }
        for r in &section.rects {
            // Amendment P2: render a RectP as its FOUR edges, NOT the `re` operator (whose
            // corner convention — lower-left + signed w/h — is a trap once Y is flipped).
            // The four edges go through the exact same Y-flip-per-endpoint line path, and
            // a frame is always solid (Visible).
            for edge in rect_edges(r) {
                emit_line(&mut s, layout.sheet_h, &edge);
            }
        }
        // Hidden edges, dashed. Set the dash pattern once, stroke, then reset to solid so
        // a later section's strokes are unaffected. The dash/gap lengths are the fixed
        // HIDDEN_DASH_MM scaled into points (deterministic).
        let hidden: Vec<&LineP> =
            section.lines.iter().filter(|l| l.kind == EdgeKind::Hidden).collect();
        if !hidden.is_empty() {
            let dash_pt = format_value(HIDDEN_DASH_MM * K);
            // `[<dash> <gap>] 0 d` sets a dashed line style with zero phase.
            s.push(b'[');
            s.extend_from_slice(dash_pt.as_bytes());
            s.push(b' ');
            s.extend_from_slice(dash_pt.as_bytes());
            s.extend_from_slice(b"] 0 d\n");
            for l in hidden {
                emit_line(&mut s, layout.sheet_h, l);
            }
            // Reset to a solid (empty) dash array.
            s.extend_from_slice(b"[] 0 d\n");
        }
        for t in &section.texts {
            emit_text(&mut s, layout.sheet_h, t);
        }
    }

    s.extend_from_slice(b"Q\n");
    s
}

/// The four edges of a rectangle frame as [`LineP`]s (top, right, bottom, left), in mm,
/// Y-down — the same frame the layout placed. Each edge carries the rect's stroke width.
fn rect_edges(r: &RectP) -> [LineP; 4] {
    // The frame's four corners (top-left origin, Y-down): left/right x and top/bottom y.
    let (xl, yt, xr, yb) = (r.x, r.y, r.x + r.w, r.y + r.h);
    let w = r.width;
    let k = EdgeKind::Visible; // a frame is always solid
    [
        LineP { x1: xl, y1: yt, x2: xr, y2: yt, width: w, kind: k }, // top
        LineP { x1: xr, y1: yt, x2: xr, y2: yb, width: w, kind: k }, // right
        LineP { x1: xr, y1: yb, x2: xl, y2: yb, width: w, kind: k }, // bottom
        LineP { x1: xl, y1: yb, x2: xl, y2: yt, width: w, kind: k }, // left
    ]
}

/// Emit one COLORED face fill (M11 `--color`): set the nonstroking color (`r g b rg`),
/// build the closed polygon path (`x0 y0 m  x1 y1 l … h`) with Y flipped per vertex like
/// the strokes, and fill it nonzero (`f`). The r/g/b components are the `0xRRGGBB` channels
/// divided by 255, printed via [`format_value`] (so 0..1). A polygon with fewer than 3
/// vertices is skipped (no degenerate path). The next stroke resets its own color (every
/// stroke is black by default — PDF has no color until an `rg`/`RG`, and we never set a
/// stroking color, so strokes stay black).
fn emit_fill(s: &mut Vec<u8>, sheet_h: f64, f: &FillP) {
    if f.points.len() < 3 {
        return;
    }
    // 0xRRGGBB → three 0..1 components.
    let r = format_value(((f.color >> 16) & 0xFF) as f64 / 255.0);
    let g = format_value(((f.color >> 8) & 0xFF) as f64 / 255.0);
    let b = format_value((f.color & 0xFF) as f64 / 255.0);
    s.extend_from_slice(r.as_bytes());
    s.push(b' ');
    s.extend_from_slice(g.as_bytes());
    s.push(b' ');
    s.extend_from_slice(b.as_bytes());
    s.extend_from_slice(b" rg\n");
    // Build the path: move to the first vertex, line to the rest, close, fill.
    for (i, &(x, y)) in f.points.iter().enumerate() {
        let xp = format_value(x * K);
        let yp = format_value((sheet_h - y) * K);
        s.extend_from_slice(xp.as_bytes());
        s.push(b' ');
        s.extend_from_slice(yp.as_bytes());
        s.extend_from_slice(if i == 0 { b" m\n" } else { b" l\n" });
    }
    // `h` closes the subpath; `f` fills it (nonzero winding).
    s.extend_from_slice(b"h f\n");
}

/// Emit one stroked line: set the line width (pt), move to the first endpoint, line to the
/// second, stroke. Y is flipped per endpoint: `y_pt = (sheet_h - y_mm) * K`. All operator
/// tokens are ASCII, so they push as bytes directly.
fn emit_line(s: &mut Vec<u8>, sheet_h: f64, l: &LineP) {
    let x1 = format_value(l.x1 * K);
    let y1 = format_value((sheet_h - l.y1) * K);
    let x2 = format_value(l.x2 * K);
    let y2 = format_value((sheet_h - l.y2) * K);
    let w = format_value(l.width * K);
    // `<w> w` sets stroke width; `m`/`l`/`S` are move/line/stroke. We set the width on
    // every line (cheap, fully deterministic) rather than track state.
    s.extend_from_slice(w.as_bytes());
    s.extend_from_slice(b" w\n");
    s.extend_from_slice(x1.as_bytes());
    s.push(b' ');
    s.extend_from_slice(y1.as_bytes());
    s.extend_from_slice(b" m ");
    s.extend_from_slice(x2.as_bytes());
    s.push(b' ');
    s.extend_from_slice(y2.as_bytes());
    s.extend_from_slice(b" l S\n");
}

/// Emit one text-show. The TextP `(x, y)` is the LEFT BASELINE — exactly the PDF text
/// origin after the Y-flip — so it maps straight to `Td`. The string is WinAnsi-encoded
/// (Amendment P1: TOTAL, never `char as u8` on a multibyte char) and `(`/`)`/`\` escaped,
/// pushed as RAW BYTES (the encoded bytes are not UTF-8).
fn emit_text(s: &mut Vec<u8>, sheet_h: f64, t: &TextP) {
    let x = format_value(t.x * K);
    let y = format_value((sheet_h - t.y) * K);
    let size = format_value(t.size * K);
    s.extend_from_slice(b"BT /F1 ");
    s.extend_from_slice(size.as_bytes());
    s.extend_from_slice(b" Tf ");
    s.extend_from_slice(x.as_bytes());
    s.push(b' ');
    s.extend_from_slice(y.as_bytes());
    s.extend_from_slice(b" Td (");
    encode_pdf_string(s, &t.content);
    s.extend_from_slice(b") Tj ET\n");
}

/// Encode a string as a PDF literal-string body, appending RAW BYTES to `out`:
/// WinAnsi-encode EVERY char to ONE byte (Amendment P1, TOTAL), then backslash-escape the
/// three bytes special inside `( … )` — `(` (0x28), `)` (0x29), `\` (0x5C). The encoded
/// bytes (e.g. 0xD7 `×`, 0x97 `—`) are NOT valid UTF-8, so this writes into a `Vec<u8>`,
/// never a `String` (pushing a byte-as-`char` into a `String` would re-encode it to
/// multibyte UTF-8 and corrupt the stream — the exact P1 trap).
fn encode_pdf_string(out: &mut Vec<u8>, content: &str) {
    for c in content.chars() {
        let b = winansi_byte(c);
        // Escape the literal-string metacharacters; everything else (including raw 0xD7
        // `×` and 0x97 `—`) is legal verbatim inside `( … )`.
        if b == b'(' || b == b')' || b == b'\\' {
            out.push(b'\\');
        }
        out.push(b);
    }
}

/// WinAnsi (CP-1252) byte for a char — TOTAL (Amendment P1, BINDING). NEVER `char as u8`
/// on a multibyte char: a `String` carries arbitrary source text (the deliverable name),
/// and a naive cast would truncate a multibyte scalar to a wrong/garbage byte. The few
/// non-Latin-1 glyphs we actually emit are mapped to their CP-1252 code points; the
/// Latin-1 printable range (`<= 0xFF`) maps 1:1 (Latin-1 ⊂ WinAnsi there); anything else
/// becomes `?` so the function is total and never panics.
fn winansi_byte(c: char) -> u8 {
    match c {
        '\u{00D7}' => 0xD7, // × MULTIPLICATION SIGN
        '\u{2014}' => 0x97, // — EM DASH
        '\u{2013}' => 0x96, // – EN DASH
        '\u{00B0}' => 0xB0, // ° DEGREE SIGN
        c if (c as u32) <= 0xFF => c as u32 as u8,
        _ => b'?',
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::draw::{LayoutSection, SectionKind, ViewDir};

    /// Build a tiny hand-rolled layout: one view with a couple of edges + a title block
    /// with a frame rect and a text row. Enough to exercise lines, rects, and text.
    fn mock_layout() -> SheetLayout {
        let view = LayoutSection {
            kind: SectionKind::View(ViewDir::Front),
            fills: Vec::new(),
            lines: vec![
                LineP { x1: 10.0, y1: 10.0, x2: 50.0, y2: 10.0, width: 0.25, kind: EdgeKind::Visible },
                LineP { x1: 50.0, y1: 10.0, x2: 50.0, y2: 40.0, width: 0.25, kind: EdgeKind::Visible },
            ],
            rects: Vec::new(),
            texts: vec![TextP { x: 10.0, y: 45.0, size: 3.0, content: "FRONT".to_string() }],
        };
        let tb = LayoutSection {
            kind: SectionKind::TitleBlock,
            fills: Vec::new(),
            lines: Vec::new(),
            rects: vec![RectP { x: 12.0, y: 170.0, w: 273.0, h: 28.0, width: 0.35 }],
            texts: vec![TextP {
                x: 15.0,
                y: 175.0,
                size: 3.0,
                content: "overall: 20 × 20 × 20 mm".to_string(),
            }],
        };
        SheetLayout { sheet_w: 297.0, sheet_h: 210.0, scale: 1.0, sections: vec![view, tb] }
    }

    #[test]
    fn winansi_is_total_and_maps_the_special_glyphs() {
        // The four glyphs we explicitly carry map to their CP-1252 bytes.
        assert_eq!(winansi_byte('\u{00D7}'), 0xD7);
        assert_eq!(winansi_byte('\u{2014}'), 0x97);
        assert_eq!(winansi_byte('\u{2013}'), 0x96);
        assert_eq!(winansi_byte('\u{00B0}'), 0xB0);
        // Latin-1 printable maps 1:1.
        assert_eq!(winansi_byte('A'), b'A');
        assert_eq!(winansi_byte('\u{00E9}'), 0xE9); // é
        // Anything outside the table / Latin-1 becomes '?', never a panic / wrong byte.
        assert_eq!(winansi_byte('\u{2192}'), b'?'); // → (multibyte, not in our table)
        assert_eq!(winansi_byte('\u{4E2D}'), b'?'); // 中 (CJK)
    }

    #[test]
    fn render_has_pdf_header_eof_catalog_and_stream() {
        let pdf = render(&mock_layout());
        assert!(pdf.starts_with(b"%PDF-1.4"), "PDF 1.4 magic header");
        assert!(contains(&pdf, b"%%EOF"), "ends with the EOF marker");
        assert!(contains(&pdf, b"/Type /Catalog"), "the document catalog");
        assert!(contains(&pdf, b"stream\n"), "the content stream introducer");
        assert!(contains(&pdf, b"endstream"), "the content stream terminator");
        // The drawing operators actually made it into the stream.
        assert!(contains(&pdf, b" l S\n"), "a stroked line path");
        assert!(contains(&pdf, b"BT /F1"), "a text-show");
    }

    #[test]
    fn hidden_line_emits_a_dash_operator_visible_only_does_not() {
        // An all-visible layout has NO `d` dash operator; a layout with a hidden edge
        // sets the dash pattern (`[<dash> <gap>] 0 d`) before stroking it, then resets.
        let solid = render(&mock_layout());
        assert!(
            !contains(&solid, b"] 0 d\n"),
            "an all-visible drawing emits no dash operator",
        );

        // Add a hidden edge to the view section.
        let mut layout = mock_layout();
        layout.sections[0].lines.push(LineP {
            x1: 10.0,
            y1: 20.0,
            x2: 50.0,
            y2: 20.0,
            width: 0.25,
            kind: EdgeKind::Hidden,
        });
        let dashed = render(&layout);
        // The dash-set operator with the fixed dash length (in pt) is present.
        let dash_pt = format_value(HIDDEN_DASH_MM * K);
        let set = format!("[{dash_pt} {dash_pt}] 0 d\n");
        assert!(contains(&dashed, set.as_bytes()), "the dash pattern is set for the hidden edge");
        // And it is reset to solid afterwards.
        assert!(contains(&dashed, b"[] 0 d\n"), "the dash pattern is reset to solid");
    }

    #[test]
    fn colored_face_emits_an_rg_fill_op_no_faces_does_not() {
        // M11 `--color`: a layout with a FillP emits an `rg` fill color op + an `h f` fill;
        // a layout with no fills emits neither (byte-for-byte the wireframe PDF).
        let plain = render(&mock_layout());
        assert!(!contains(&plain, b" rg\n"), "no fills ⇒ no `rg` color op");
        assert!(!contains(&plain, b"h f\n"), "no fills ⇒ no fill op");

        let mut layout = mock_layout();
        layout.sections[0].fills.push(FillP {
            points: vec![(10.0, 10.0), (50.0, 10.0), (50.0, 40.0), (10.0, 40.0)],
            color: 0xE06666,
        });
        let colored = render(&layout);
        assert!(contains(&colored, b" rg\n"), "a fill sets a nonstroking color (`rg`)");
        assert!(contains(&colored, b"h f\n"), "a fill closes and fills the path (`h f`)");
        // The exact red channel 0xE0/255 ≈ 0.878 leads the `rg` triple.
        let r = format_value(0xE0 as f64 / 255.0);
        assert!(contains(&colored, r.as_bytes()), "the red channel is format_value'd 0..1");
    }

    #[test]
    fn xref_offsets_each_point_at_an_obj_header() {
        // The offset-drift guard (§6): parse the five 20-byte in-use xref entries, index
        // into the bytes at each recorded offset, and assert each lands EXACTLY on the
        // matching `N 0 obj` introducer. If any offset computation drifted by even one
        // byte this fails — the validity crux made testable.
        let pdf = render(&mock_layout());

        // Locate the xref subsection. After "xref\n0 6\n" comes the free entry (20 bytes)
        // then five in-use entries (20 bytes each).
        let xref_kw = find(&pdf, b"xref\n0 6\n").expect("xref subsection present");
        let entries_start = xref_kw + b"xref\n0 6\n".len();
        // Skip the 20-byte free entry (object 0).
        let free = &pdf[entries_start..entries_start + 20];
        assert_eq!(free, b"0000000000 65535 f \n", "free-list head entry, 20 bytes");

        for n in 1..=5usize {
            let off = entries_start + 20 /* free */ + (n - 1) * 20;
            let entry = &pdf[off..off + 20];
            assert_eq!(entry.len(), 20, "every xref entry is exactly 20 bytes");
            // Parse the 10-digit offset field.
            let digits = std::str::from_utf8(&entry[0..10]).expect("ascii digits");
            let obj_off: usize = digits.parse().expect("a decimal offset");
            // Index into the file at that offset: it MUST begin "N 0 obj".
            let header = format!("{n} 0 obj");
            let at = &pdf[obj_off..obj_off + header.len()];
            assert_eq!(
                at,
                header.as_bytes(),
                "xref offset for object {n} must point at its `{n} 0 obj` header",
            );
        }
    }

    #[test]
    fn render_is_byte_identical_across_runs() {
        // Determinism: same layout ⇒ byte-identical PDF (no timestamps, fixed order).
        let a = render(&mock_layout());
        let b = render(&mock_layout());
        assert_eq!(a, b, "the PDF must be byte-identical across runs");
    }

    #[test]
    fn title_with_non_latin1_chars_renders_without_panic_and_clean_bytes() {
        // Amendment P1 test: a title carrying a multibyte char (`→`), an accented Latin-1
        // char (`é`), and a degree sign (`°`) must render without panic, and the content
        // stream must contain ONLY valid single bytes — no multibyte scalar leaked
        // through (which a naive `char as u8` would have produced).
        let mut layout = mock_layout();
        if let Some(tb) = layout.sections.iter_mut().find(|s| s.kind == SectionKind::TitleBlock)
        {
            tb.texts.push(TextP {
                x: 15.0,
                y: 185.0,
                size: 3.0,
                content: "é→° plate".to_string(),
            });
        }
        let pdf = render(&layout); // must not panic
        assert!(pdf.starts_with(b"%PDF-1.4"));

        // The encoded form: é→0xE9, →→'?', °→0xB0, ' plate' verbatim. Find it in the bytes.
        let expected: &[u8] = &[0xE9, b'?', 0xB0, b' ', b'p', b'l', b'a', b't', b'e'];
        assert!(
            contains(&pdf, expected),
            "the WinAnsi-encoded title must appear as clean single bytes",
        );
    }

    // --- tiny byte-search helpers (no deps) ---

    /// Whether `hay` contains the contiguous byte sequence `needle`.
    fn contains(hay: &[u8], needle: &[u8]) -> bool {
        find(hay, needle).is_some()
    }

    /// The index of the first occurrence of `needle` in `hay`, if any.
    fn find(hay: &[u8], needle: &[u8]) -> Option<usize> {
        if needle.is_empty() || needle.len() > hay.len() {
            return None;
        }
        (0..=hay.len() - needle.len()).find(|&i| &hay[i..i + needle.len()] == needle)
    }
}
