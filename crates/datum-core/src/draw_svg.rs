//! Deterministic, dependency-free SVG export (`datum draw … .svg`) of the ONE shared
//! [`SheetLayout`], like its PDF and PNG siblings ([`crate::draw_pdf`], [`crate::draw_png`]).
//!
//! Every section is one `<g>` that says what it is: `data-view`, `data-section`,
//! `data-balloon`, `data-part-list` or `data-title-block`. Every number prints via
//! [`format_value`] and everything iterates in fixed order (no `HashMap`), so the output is
//! BYTE-IDENTICAL across runs.

use crate::draw::{CircleP, LineP, SectionKind, SheetLayout, HIDDEN_DASH_MM};
use crate::geom::EdgeKind;
use crate::ir::format_value;
use std::fmt::Write as _;

/// Render a placed [`SheetLayout`] as a newline-terminated SVG.
pub fn render(layout: &SheetLayout) -> String {
    let mut out = String::new();
    let _ = writeln!(out, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
    let _ = writeln!(
        out,
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {} {}" width="{}mm" height="{}mm">"#,
        format_value(layout.sheet_w),
        format_value(layout.sheet_h),
        format_value(layout.sheet_w),
        format_value(layout.sheet_h),
    );
    for section in &layout.sections {
        let (what, value) = match &section.kind {
            SectionKind::View(dir) => ("view", escape_xml(dir.label())),
            SectionKind::Exploded => ("view", "EXPLODED".to_string()),
            SectionKind::Section(label) => ("section", escape_xml(label)),
            SectionKind::Balloon { number, .. } => ("balloon", number.to_string()),
            SectionKind::PartList => ("part-list", "1".to_string()),
            SectionKind::TitleBlock => ("title-block", "1".to_string()),
        };
        let _ = writeln!(out, r#"  <g data-{what}="{value}">"#);
        // SHADED mode (M11 `--color`): a view with a raster embeds it as a base64 PNG
        // `<image>` at its placed rect — INSTEAD of the wireframe lines (the raster already
        // carries shaded surfaces + black edges).
        if let (Some(raster), Some((px, py, pw, ph))) = (&section.shaded, section.placed) {
            let png = crate::draw_png::encode_rgb_png(raster.w, raster.h, &raster.rgb);
            let _ = writeln!(
                out,
                r#"    <image x="{}" y="{}" width="{}" height="{}" href="data:image/png;base64,{}"/>"#,
                format_value(px),
                format_value(py),
                format_value(pw),
                format_value(ph),
                base64_encode(&png),
            );
        } else {
            for l in &section.lines {
                line(&mut out, l);
            }
        }
        for r in &section.rects {
            let _ = writeln!(
                out,
                r#"    <rect x="{}" y="{}" width="{}" height="{}" fill="none" stroke="black" stroke-width="{}"/>"#,
                format_value(r.x),
                format_value(r.y),
                format_value(r.w),
                format_value(r.h),
                format_value(r.width),
            );
        }
        for c in section.kind.circles() {
            circle(&mut out, c);
        }
        for t in &section.texts {
            let _ = writeln!(
                out,
                r#"    <text x="{}" y="{}" font-family="monospace" font-size="{}">{}</text>"#,
                format_value(t.x),
                format_value(t.y),
                format_value(t.size),
                escape_xml(&t.content),
            );
        }
        // Robot-grasp overlay lines, drawn ON TOP in their own color. None on a
        // non-robot-plan sheet.
        for o in &section.overlay {
            let _ = writeln!(
                out,
                r#"    <line x1="{}" y1="{}" x2="{}" y2="{}" stroke="rgb({},{},{})" stroke-width="{}"/>"#,
                format_value(o.x1),
                format_value(o.y1),
                format_value(o.x2),
                format_value(o.y2),
                o.color[0],
                o.color[1],
                o.color[2],
                format_value(o.width),
            );
        }
        let _ = writeln!(out, "  </g>");
    }
    let _ = writeln!(out, "</svg>");
    out
}

/// A hidden edge gets a fixed (deterministic) dash pattern in mm user units; a visible edge
/// has no dash attribute.
fn line(out: &mut String, l: &LineP) {
    let dash = match l.kind {
        EdgeKind::Visible => String::new(),
        EdgeKind::Hidden => format!(
            r#" stroke-dasharray="{} {}""#,
            format_value(HIDDEN_DASH_MM),
            format_value(HIDDEN_DASH_MM),
        ),
    };
    let _ = writeln!(
        out,
        r#"    <line x1="{}" y1="{}" x2="{}" y2="{}" stroke="black" stroke-width="{}"{}/>"#,
        format_value(l.x1),
        format_value(l.y1),
        format_value(l.x2),
        format_value(l.y2),
        format_value(l.width),
        dash,
    );
}

fn circle(out: &mut String, c: &CircleP) {
    let drawn = match c.width {
        Some(width) => format!(
            r#"fill="none" stroke="black" stroke-width="{}""#,
            format_value(width)
        ),
        None => r#"fill="black""#.to_string(),
    };
    let _ = writeln!(
        out,
        r#"    <circle cx="{}" cy="{}" r="{}" {drawn}/>"#,
        format_value(c.x),
        format_value(c.y),
        format_value(c.r),
    );
}

/// Escape a string for inclusion in SVG/XML text content and double-quoted attribute
/// values. `&` is replaced FIRST (so the `&` it introduces in the other replacements is
/// not double-escaped), then `<`, `>`, `"`. Pure char math, fully deterministic — every
/// piece of DYNAMIC text written into the SVG (title-block rows, view labels, the
/// `data-view` attribute) runs through this so a `&`/`<`/`>`/`"` in a user's `emit` name
/// never produces malformed XML. Machine-generated numeric coordinates are NOT escaped.
pub(crate) fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Standard-alphabet base64 encode (RFC 4648), with `=` padding — a tiny deterministic
/// encoder (std ships none) used only to inline a shaded PNG into an SVG `data:` URI. Pure
/// byte math, no allocation churn beyond the output `String`, fully deterministic.
pub(crate) fn base64_encode(data: &[u8]) -> String {
    const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    let (chunks, rem) = data.as_chunks::<3>();
    for c in chunks {
        let n = ((c[0] as u32) << 16) | ((c[1] as u32) << 8) | (c[2] as u32);
        out.push(ALPHABET[((n >> 18) & 0x3F) as usize] as char);
        out.push(ALPHABET[((n >> 12) & 0x3F) as usize] as char);
        out.push(ALPHABET[((n >> 6) & 0x3F) as usize] as char);
        out.push(ALPHABET[(n & 0x3F) as usize] as char);
    }
    // The final 1 or 2 leftover bytes pad with `=`.
    match rem.len() {
        1 => {
            let n = (rem[0] as u32) << 16;
            out.push(ALPHABET[((n >> 18) & 0x3F) as usize] as char);
            out.push(ALPHABET[((n >> 12) & 0x3F) as usize] as char);
            out.push('=');
            out.push('=');
        }
        2 => {
            let n = ((rem[0] as u32) << 16) | ((rem[1] as u32) << 8);
            out.push(ALPHABET[((n >> 18) & 0x3F) as usize] as char);
            out.push(ALPHABET[((n >> 12) & 0x3F) as usize] as char);
            out.push(ALPHABET[((n >> 6) & 0x3F) as usize] as char);
            out.push('=');
        }
        _ => {}
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::draw::{title_block, LayoutSection, SheetFormat};

    /// A balloon in the middle of a sheet of 40 x 30 mm, its dot 10 mm to the right.
    fn balloon() -> SheetLayout {
        let circle = |x, r, width| CircleP {
            x,
            y: 15.0,
            r,
            width,
        };
        let number = SectionKind::Balloon {
            number: 7,
            circle: circle(20.0, 4.0, Some(0.25)),
            end: circle(30.0, 0.8, None),
        };
        SheetLayout {
            sheet_w: 40.0,
            sheet_h: 30.0,
            scale: 1.0,
            sections: vec![LayoutSection {
                kind: number,
                rects: Vec::new(),
                texts: Vec::new(),
                ..title_block((40.0, 30.0), std::array::from_fn(|_| String::new()))
            }],
        }
    }

    #[test]
    fn every_writer_draws_the_circles_of_a_balloon() {
        let layout = balloon();
        let svg = render(&layout);
        assert!(svg.contains(r#"<g data-balloon="7">"#), "{svg}");
        assert!(svg.contains(r#"<circle cx="20" cy="15" r="4" fill="none" stroke="black""#));
        assert!(svg.contains(r#"<circle cx="30" cy="15" r="0.8" fill="black"/>"#));

        let pdf = SheetFormat::Pdf.render(&layout);
        let pdf = String::from_utf8_lossy(&pdf);
        assert_eq!(
            pdf.matches(" c").count(),
            2 * 4,
            "four quarters each: {pdf}"
        );
        assert!(pdf.contains(" s\n") && pdf.contains(" f\n"));

        // One byte a pixel and four pixels a mm, after the headers and one filter byte a row.
        let (w, h) = (160, 120);
        let png = SheetFormat::Png.render(&layout);
        let pixels = &png[png.len() - 12 - 8 - h * (w + 1)..];
        let ink = |x: f64, y: f64| {
            let (x, y) = ((x * 4.0) as usize, (y * 4.0) as usize);
            pixels[y * (w + 1) + 1 + x] == 0
        };
        for (x, y) in [(23.9, 15.0), (16.0, 15.0), (20.0, 11.0), (20.0, 18.9)] {
            assert!(ink(x, y), "{x} {y} is on the circle");
        }
        assert!(!ink(20.0, 15.0) && !ink(25.0, 15.0) && !ink(23.4, 18.4));
        assert!(ink(30.0, 15.0) && ink(30.4, 15.4) && !ink(31.2, 15.0));
    }
}
