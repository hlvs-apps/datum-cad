//! Manufacturing contours in the plate's XY cutting frame. Each closed loop
//! starts at its first vertex. A bulge is tan(signed included angle / 4).
use crate::geom::{GeometryError, GeometryResult};
use cavalier_contours::polyline::{
    seg_distance_is_greater_than, seg_midpoint, PlineContainsResult, PlineSource, PlineSourceMut,
    Polyline,
};
use std::fmt::Write;

#[derive(Clone, Debug)]
pub struct CutProfile {
    bounds: [f64; 4],
    pub thickness_mm: f64,
    kerf_mm: f64,
    loops: Vec<Polyline>,
}

impl CutProfile {
    /// Decode the kernel's sheet thickness followed by ordered
    /// (loop index, x, y, outgoing bulge) records. Inner loops precede the outline.
    pub fn from_records(records: &[f64], kerf_mm: f64) -> GeometryResult<Self> {
        let invalid = || GeometryError::new("invalid laser profile from geometry backend");
        let Some((&thickness_mm, data)) = records.split_first() else {
            return Err(invalid());
        };
        let (vertices, remainder) = data.as_chunks::<4>();
        if !records.iter().all(|v| v.is_finite())
            || thickness_mm <= 0.0
            || !kerf_mm.is_finite()
            || kerf_mm < 0.0
            || !remainder.is_empty()
        {
            return Err(invalid());
        }
        let mut loops: Vec<Polyline> = Vec::new();
        for v in vertices {
            if v[0] == loops.len() as f64 {
                loops.push(Polyline::new_closed());
            }
            if v[0] + 1.0 != loops.len() as f64 {
                return Err(invalid());
            }
            loops.last_mut().ok_or_else(invalid)?.add(v[1], v[2], v[3]);
        }
        if loops.is_empty() || loops.iter().any(|l| l.vertex_count() < 2) {
            return Err(invalid());
        }
        // Spatial checks on the actual vectors catch a curved hole crossing an
        // adjacent boundary after conversion to chords.
        if loops
            .iter()
            .any(|p| p.area() == 0.0 || p.scan_for_self_intersect())
        {
            return Err(GeometryError::new(
                "laser boundary is degenerate or self-intersecting",
            ));
        }
        let (outline, holes) = loops.split_last().ok_or_else(invalid)?;
        for (i, hole) in holes.iter().enumerate() {
            if outline.contains(hole) != PlineContainsResult::Pline2InsidePline1
                || holes[..i]
                    .iter()
                    .any(|h| h.contains(hole) != PlineContainsResult::Disjoint)
            {
                return Err(GeometryError::new(
                    "laser plate has touching or overlapping cut boundaries",
                ));
            }
        }
        let outer = loops.len() - 1;
        if kerf_mm > 0.0 {
            for (i, boundary) in loops.iter_mut().enumerate() {
                *boundary = offset_boundary(boundary, kerf_mm / 2.0, i == outer)?;
            }
        }
        let bounds = loops[outer].extents().ok_or_else(invalid)?;
        Ok(Self {
            bounds: [bounds.min_x, bounds.min_y, bounds.max_x, bounds.max_y],
            thickness_mm,
            kerf_mm,
            loops,
        })
    }

    /// Physical millimetres. Reflect Y once for SVG's downward page coordinates.
    pub fn svg(&self) -> String {
        let [xmin, ymin, xmax, ymax] = self.bounds;
        let (w, h) = (xmax - xmin, ymax - ymin);
        let mut out = format!("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w}mm\" height=\"{h}mm\" viewBox=\"{xmin} {} {w} {h}\" data-stock-mm=\"{}\" data-kerf-mm=\"{}\">\n<g fill=\"none\" stroke=\"black\" stroke-width=\"0.01\">\n", -ymax, self.thickness_mm, self.kerf_mm);
        for contour in &self.loops {
            let start = contour[0];
            let _ = write!(out, "<path d=\"M {} {}", start.x, -start.y);
            for (a, end) in contour.iter_segments() {
                let (x, y) = (end.x, -end.y);
                if a.bulge == 0.0 {
                    let _ = write!(out, " L {x} {y}");
                } else {
                    let b = a.bulge;
                    let radius = (end.x - a.x).hypot(end.y - a.y) * (1.0 + b * b) / (4.0 * b.abs());
                    let _ = write!(
                        out,
                        " A {radius} {radius} 0 {} {} {x} {y}",
                        u8::from(b.abs() > 1.0),
                        u8::from(b < 0.0)
                    );
                }
            }
            out.push_str(" Z\"/>\n");
        }
        out.push_str("</g>\n</svg>\n");
        out
    }

    /// ASCII DXF R2000. One closed lightweight polyline per cut, in model mm.
    pub fn dxf(&self) -> String {
        let mut out = format!("999\ndatum laser_cut: stock {} mm, applied kerf {} mm\n0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1015\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n", self.thickness_mm, self.kerf_mm);
        for (i, vertices) in self.loops.iter().enumerate() {
            let _ = writeln!(
                out,
                "0\nLWPOLYLINE\n5\n{:X}\n100\nAcDbEntity\n8\n0\n100\nAcDbPolyline\n90\n{}\n70\n1",
                0x100 + i,
                vertices.vertex_count()
            );
            for v in &vertices.vertex_data {
                let _ = writeln!(out, "10\n{}\n20\n{}\n42\n{}", v.x, v.y, v.bulge);
            }
        }
        out.push_str("0\nENDSEC\n0\nEOF\n");
        out
    }
}

/// Positive offsets run left of the oriented contour. The outer path grows
/// while holes shrink, regardless of the orientation supplied by the kernel.
fn offset_boundary(boundary: &Polyline, radius: f64, outer: bool) -> GeometryResult<Polyline> {
    let sign = boundary.area().signum();
    let offset = if outer { -sign * radius } else { sign * radius };
    let mut paths = boundary.parallel_offset(offset);
    let fail = || GeometryError::new("kerf collapses, splits or obscures a cut feature");
    if paths.len() != 1 {
        return Err(fail());
    }
    let path = paths.pop().ok_or_else(fail)?;
    let inside = if outer {
        PlineContainsResult::Pline1InsidePline2
    } else {
        PlineContainsResult::Pline2InsidePline1
    };
    if !path.is_closed
        || path.vertex_count() < 2
        || path.scan_for_self_intersect()
        || boundary.contains(&path) != inside
    {
        return Err(fail());
    }
    // A narrow open slot can disappear while leaving one closed outer path.
    // Require a reachable midpoint on every source segment, including arcs.
    let index = path.create_approx_aabb_index();
    let reach = radius + 1e-6;
    for (a, b) in boundary.iter_segments() {
        let p = seg_midpoint(a, b);
        let nearby = index.query(p.x - reach, p.y - reach, p.x + reach, p.y + reach);
        if !nearby.into_iter().any(|i| {
            !seg_distance_is_greater_than(
                path[i],
                path[path.next_wrapping_index(i)],
                p,
                reach,
                1e-8,
            )
        }) {
            return Err(fail());
        }
    }
    Ok(path)
}
