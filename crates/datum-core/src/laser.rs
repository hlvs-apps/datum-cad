//! Manufacturing contours in the plate's XY cutting frame. Each closed loop
//! starts at its first vertex. A bulge is tan(signed included angle / 4).
use crate::geom::{GeometryError, GeometryResult};
use cavalier_contours::core::math::{angle, delta_angle, Vector2};
use cavalier_contours::polyline::{
    seg_arc_radius_and_center, seg_closest_point, PlineContainsResult, PlineSource, PlineSourceMut,
    PlineVertex, Polyline,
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
    // Cavalier's intersection predicates have absolute tolerances. Use a
    // local frame with at least one unit per beam radius so a fine kerf
    // remains distinct from the original contour, including at a large origin.
    let origin = boundary[0].pos();
    let unit = radius.min(1.0);
    let unresolved =
        || GeometryError::new("laser kerf is below numeric resolution at this coordinate");
    let mut local = boundary.clone();
    for v in &mut local.vertex_data {
        if [v.x, v.y].into_iter().any(|c| c.abs() + radius == c.abs()) {
            return Err(unresolved());
        }
        v.x = (v.x - origin.x) / unit;
        v.y = (v.y - origin.y) / unit;
    }
    let boundary = &local;
    let radius = radius / unit;
    let sign = boundary.area().signum();
    let offset = if outer { -sign * radius } else { sign * radius };
    let mut paths = boundary.parallel_offset(offset);
    let fail = || GeometryError::new("kerf collapses, splits or obscures a cut feature");
    if paths.len() != 1 {
        return Err(fail());
    }
    let mut path = paths.pop().ok_or_else(fail)?;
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
    // The disk swept by the beam may round an inside corner by at most
    // one beam radius: every nominal point must be within 2r of its centerline.
    if !boundary_reachable(boundary, &path, 2.0 * radius) {
        return Err(fail());
    }
    for v in &mut path.vertex_data {
        v.x = v.x.mul_add(unit, origin.x);
        v.y = v.y.mul_add(unit, origin.y);
    }
    Ok(path)
}

type Vertex = PlineVertex<f64>;

/// Prove coverage over complete source segments. The spatial index limits the
/// candidates to cutter segments within reach of the interval midpoint.
fn boundary_reachable(source: &Polyline, path: &Polyline, reach: f64) -> bool {
    let index = path.create_approx_aabb_index();
    let mut pending = Vec::new();
    for edge in source.iter_segments() {
        pending.push(edge);
        while let Some((a, b)) = pending.pop() {
            let chord = b.pos() - a.pos();
            let mid = a.pos() + (chord - chord.perp().scale(a.bulge)).scale(0.5);
            let midpoint_span = (mid - a.pos()).length().max((mid - b.pos()).length());
            let mut midpoint_reachable = false;
            let nearby = index.query(mid.x - reach, mid.y - reach, mid.x + reach, mid.y + reach);
            let covered = nearby.into_iter().any(|i| {
                let c = path[i];
                let d = path[path.next_wrapping_index(i)];
                // Cavalier treats extremely small bulges as lines. Include
                // their sagitta when using a chord point as a distance witness.
                let chord_error = if c.bulge_is_zero() {
                    (d.pos() - c.pos()).length() * c.bulge.abs() / 2.0
                } else {
                    0.0
                };
                let distance = |p: Vector2<f64>| {
                    (p - seg_closest_point(c, d, p, f64::EPSILON)).length() + chord_error
                };
                let mid_dist = distance(mid);
                if mid_dist > reach {
                    return false;
                }
                midpoint_reachable = true;
                // Any point of a line or circular arc (at most a half turn)
                // is no farther from its midpoint than its farthest endpoint.
                if mid_dist + midpoint_span <= reach {
                    return true;
                }
                if c.bulge_is_zero() {
                    // A line's reach is a convex capsule. The sagitta bounds
                    // the distance between a curved source and its chord.
                    let sagitta = (b.pos() - a.pos()).length() * a.bulge.abs() / 2.0;
                    return distance(a.pos()).max(distance(b.pos())) + sagitta <= reach;
                }
                if !a.bulge_is_zero() && !a.pos().fuzzy_eq(b.pos()) && !c.pos().fuzzy_eq(d.pos()) {
                    return arc_distance_bound(a, b, c, d) <= reach;
                }
                false
            });
            if covered {
                continue;
            }
            if !midpoint_reachable || mid == a.pos() || mid == b.pos() {
                return false;
            }
            let half_bulge = (0.5 * a.bulge.atan()).tan();
            let middle = Vertex::from_vector2(mid, half_bulge);
            pending.push((a.with_bulge(half_bulge), middle));
            pending.push((middle, b));
        }
    }
    true
}

/// Match source points to the same polar angle on the cutter arc, clamped
/// to its angular interval. The angle outside that interval bounds the
/// remaining travel on the cutter circle. Concentric arcs certify in one step
/// even for long arcs and very small kerfs.
fn arc_distance_bound(a: Vertex, b: Vertex, c: Vertex, d: Vertex) -> f64 {
    let (rs, cs) = seg_arc_radius_and_center(a, b);
    let (rt, ct) = seg_arc_radius_and_center(c, d);
    let source_half_sweep = 2.0 * a.bulge.atan();
    let target_half_sweep = 2.0 * c.bulge.atan();
    let source_angle = angle(cs, a.pos()) + source_half_sweep;
    let target_angle = angle(ct, c.pos()) + target_half_sweep;
    let gap = (delta_angle(source_angle, target_angle).abs() + source_half_sweep.abs()
        - target_half_sweep.abs())
    .max(0.0);
    (cs - ct).length() + (rs - rt).abs() + rt * gap
}
