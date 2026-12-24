//! Manufacturing contours in the plate's XY cutting frame. Each closed loop
//! starts at its first vertex. A bulge is tan(signed included angle / 4).
use crate::areas::{holes_fit, is_simple};
use crate::geom::{GeometryError, GeometryResult};
use cavalier_contours::core::math::{angle, delta_angle, Vector2};
use cavalier_contours::polyline::{
    seg_arc_radius_and_center, seg_closest_point, seg_tangent_vector, PlineContainsResult,
    PlineSource, PlineSourceMut, PlineVertex, Polyline,
};
use cavalier_contours::static_aabb2d_index::StaticAABB2DIndex;
use std::collections::BTreeMap;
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
        if !loops.iter().all(is_simple) {
            return Err(GeometryError::new(
                "laser boundary is degenerate or self-intersecting",
            ));
        }
        let (outline, holes) = loops.split_last().ok_or_else(invalid)?;
        if !holes_fit(outline, holes) {
            return Err(GeometryError::new(
                "laser plate has touching or overlapping cut boundaries",
            ));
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

/// The sharpest corner of a cut the round beam may leave rounded, in degrees. It stops
/// `(1 / sin(angle / 2) - 1) / 2` kerf widths before the tip: 3.3 at this angle.
const SHARPEST_CORNER_DEG: f64 = 15.0;
/// The same in radians, a hair less: a corner of exactly this angle counts as reached.
const SHARPEST_CORNER: f64 = (SHARPEST_CORNER_DEG - 0.001) * std::f64::consts::PI / 180.0;
/// Two directions this near to each other are the same, in radians.
const ANGLE_TOLERANCE: f64 = 1e-6;

/// Positive offsets run left of the oriented contour. The outer path grows
/// while holes shrink, regardless of the orientation supplied by the kernel.
fn offset_boundary(boundary: &Polyline, radius: f64, outer: bool) -> GeometryResult<Polyline> {
    // Cavalier's intersection predicates have absolute tolerances. Use a
    // local frame with at least one unit per beam radius so a fine kerf
    // remains distinct from the original contour, including at a large origin.
    let kerf = 2.0 * radius;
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
    let lost = |what: &str, at: Vector2<f64>| {
        let [x, y] = [at.x * unit + origin.x, at.y * unit + origin.y];
        GeometryError::new(format!(
            "{what} at ({x:.3}, {y:.3}) mm of the cut plane, with a kerf of {kerf} mm"
        ))
    };
    if let Some(at) = gap_between(&paths) {
        return Err(lost("the cut is narrower than the kerf", at));
    }
    let collapsed = || {
        let at = boundary.extents().map_or(boundary[0].pos(), |e| {
            Vector2::new((e.min_x + e.max_x) / 2.0, (e.min_y + e.max_y) / 2.0)
        });
        lost("the kerf is too wide for the contour around", at)
    };
    let mut path = paths.pop().ok_or_else(collapsed)?;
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
        return Err(collapsed());
    }
    if let Some(at) = first_lost_point(boundary, &path, offset) {
        return Err(lost(
            &format!(
                "the beam does not reach the edge (a slot narrower than the kerf, or a corner \
                 sharper than {SHARPEST_CORNER_DEG} degrees)"
            ),
            at,
        ));
    }
    for v in &mut path.vertex_data {
        v.x = v.x.mul_add(unit, origin.x);
        v.y = v.y.mul_add(unit, origin.y);
    }
    Ok(path)
}

/// The middle of the shortest way from the first of several `paths` to another one: the neck
/// the beam cannot pass.
fn gap_between(paths: &[Polyline]) -> Option<Vector2<f64>> {
    let (first, others) = paths.split_first()?;
    let ways = others.iter().flat_map(|other| {
        [(first, other), (other, first)]
            .into_iter()
            .flat_map(|(from, to)| {
                from.vertex_data.iter().flat_map(|v| {
                    to.iter_segments()
                        .map(|(c, d)| (v.pos(), seg_closest_point(c, d, v.pos(), f64::EPSILON)))
                })
            })
    });
    ways.min_by(|(a, b), (c, d)| (*a - *b).length().total_cmp(&(*c - *d).length()))
        .map(|(a, b)| (a + b).scale(0.5))
}

type Vertex = PlineVertex<f64>;

/// A corner of the cut in which the beam turns.
struct Corner {
    /// The beam's direction as it arrives and as it leaves.
    beam: [Vector2<f64>; 2],
    /// Where the beam touches the boundary on arriving and on leaving, and the tip of
    /// [`SHARPEST_CORNER_DEG`] over these two points: the boundary may stay out of the beam's reach
    /// in this triangle.
    triangle: [Vector2<f64>; 3],
}

/// The corner in which the beam turns at vertex `i` of its `path` (`offset` to the left of the
/// boundary). `None` for a turn whose triangle the beam reaches anyway, such as between two chords
/// of a curve.
fn corner_at(path: &Polyline, i: usize, offset: f64) -> Option<Corner> {
    let before = path[path.prev_wrapping_index(i)];
    let here = path[i];
    let after = path[path.next_wrapping_index(i)];
    let center = here.pos();
    let arriving = seg_tangent_vector(before, here, center).normalize();
    let leaving = seg_tangent_vector(here, after, center).normalize();
    if arriving.perp_dot(leaving) * offset <= 0.0 {
        return None; // round the outside of the material
    }
    let ahead = arriving - leaving;
    let height = 0.5 * offset.abs() / (0.5 * SHARPEST_CORNER).tan();
    let [first, second] = [arriving, leaving].map(|d| center - d.perp().scale(offset));
    let tip = (first + second).scale(0.5) + ahead.scale(height);
    ((tip - center).length() > 2.0 * offset.abs()).then_some(Corner {
        beam: [arriving, leaving],
        triangle: [first, second, tip],
    })
}

/// The boundary between the two points where the beam touches it in a corner.
struct Stretch {
    /// Its first edge, and how many follow.
    first: usize,
    following: usize,
    /// Where it does not narrow to one tip, if anywhere.
    slot: Option<Vector2<f64>>,
}

impl Stretch {
    /// Whether it has the edge `i` of a boundary of `count` edges.
    fn has(&self, i: usize, count: usize) -> bool {
        (i + count - self.first) % count <= self.following
    }
}

/// The stretch of `source` that the beam leaves in `corner`. It narrows to one tip when it goes in
/// and comes out once, and no part of the way out runs at less than [`SHARPEST_CORNER_DEG`] to an
/// earlier part of the way in. The sides of a slot are parallel, so a corner that goes on as one
/// does not.
fn stretch_in(
    source: &Polyline,
    index: &StaticAABB2DIndex<f64>,
    corner: &Corner,
    offset: f64,
) -> Option<Stretch> {
    let [from, to, _] = corner.triangle;
    let near = 0.01 * offset.abs();
    let touched = |p: Vector2<f64>| {
        let distance = |i: usize| {
            let (a, b) = (source[i], source[source.next_wrapping_index(i)]);
            (p - seg_closest_point(a, b, p, f64::EPSILON)).length()
        };
        index
            .query(p.x - near, p.y - near, p.x + near, p.y + near)
            .into_iter()
            .min_by(|i, j| distance(*i).total_cmp(&distance(*j)).then(i.cmp(j)))
    };
    let (first, last) = (touched(from)?, touched(to)?);
    let count = source.vertex_count();
    let following = (last + count - first) % count;
    let stretch = |slot| {
        Some(Stretch {
            first,
            following,
            slot,
        })
    };

    // How far the boundary has turned since the first touch point, positive the corner's way.
    let turn = |a: Vector2<f64>, b: Vector2<f64>| offset.signum() * a.perp_dot(b).atan2(a.dot(b));
    let [arriving, leaving] = corner.beam;
    let whole = turn(arriving, leaving);
    let widest = std::f64::consts::PI - SHARPEST_CORNER;
    let (mut turned, mut least, mut direction, mut comes_out) = (0.0_f64, 0.0_f64, arriving, false);
    for step in 0..=following {
        let i = (first + step) % count;
        let (a, b) = (source[i], source[source.next_wrapping_index(i)]);
        let start = if step == 0 { from } else { a.pos() };
        let end = if step == following { to } else { b.pos() };
        if start.fuzzy_eq_eps(end, 1e-5) {
            continue; // too short to have a direction
        }
        if step > 0 && step < following && a.bulge.abs() >= 1.0 {
            return stretch(Some(end)); // half a circle
        }
        for p in [start, end] {
            let next = seg_tangent_vector(a, b, p);
            turned += turn(direction, next);
            direction = next;
            least = least.min(turned);
            let out = turned > 0.5 * whole;
            if turned - least > widest + ANGLE_TOLERANCE || comes_out && !out {
                return stretch(Some(p));
            }
            comes_out = out;
        }
    }
    // Anything else has gone round once more.
    let rest = turned + turn(direction, leaving) - whole;
    stretch((rest.abs() > 1.0).then_some(to))
}

/// Whether the segment from `a` to `b` lies in the triangle `corner`: its ends and, for an arc,
/// the point where the tangents of its ends meet.
fn lies_in(corner: &[Vector2<f64>; 3], a: Vertex, b: Vertex) -> bool {
    let chord = b.pos() - a.pos();
    let tangents_meet =
        (a.pos() + b.pos()).scale(0.5) - chord.perp().scale(a.bulge / (1.0 - a.bulge * a.bulge));
    a.bulge.abs() < 1.0
        && [a.pos(), b.pos(), tangents_meet]
            .into_iter()
            .all(|p| holds(corner, p))
}

fn holds(corner: &[Vector2<f64>; 3], p: Vector2<f64>) -> bool {
    let side = |i: usize| {
        let from = corner[i];
        (corner[(i + 1) % 3] - from).perp_dot(p - from)
    };
    let sides = [side(0), side(1), side(2)];
    sides.iter().all(|s| *s >= 0.0) || sides.iter().all(|s| *s <= 0.0)
}

/// A point of `source` the beam on `path` (`offset` to its left) loses, `None` when it loses none.
/// A round beam of radius r leaves up to r of an inside corner of 60 degrees or more, so every point
/// within 2r of its centerline is cut. A point farther away has to lie in a corner of the
/// path ([`corner_at`]) that narrows to a tip ([`stretch_in`]). The proof covers complete
/// source segments. The spatial index limits the candidates to cutter segments within reach of the
/// interval midpoint.
fn first_lost_point(source: &Polyline, path: &Polyline, offset: f64) -> Option<Vector2<f64>> {
    let reach = 2.0 * offset.abs();
    // The farthest tip of a corner from the path.
    let corner_reach = offset.abs() / (0.5 * SHARPEST_CORNER).sin();
    let index = path.create_approx_aabb_index();
    let mut source_index = None;
    // The corners looked at so far, by their vertex of the path.
    let mut corners: BTreeMap<usize, Option<(Corner, Stretch)>> = BTreeMap::new();
    let mut pending = Vec::new();
    for (number, edge) in source.iter_segments().enumerate() {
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
            let last = mid == a.pos() || mid == b.pos();
            if !midpoint_reachable || last {
                // Out of reach, unless in a corner. `corner_reach` finds the turns whose
                // triangle can hold the midpoint.
                let turns = index.query(
                    mid.x - corner_reach,
                    mid.y - corner_reach,
                    mid.x + corner_reach,
                    mid.y + corner_reach,
                );
                let (mut in_corner, mut holds_all, mut slot) = (false, false, None);
                for i in turns {
                    let corner = corners.entry(i).or_insert_with(|| {
                        let corner = corner_at(path, i, offset)?;
                        let edges =
                            source_index.get_or_insert_with(|| source.create_approx_aabb_index());
                        let stretch = stretch_in(source, edges, &corner, offset)?;
                        Some((corner, stretch))
                    });
                    let Some((corner, stretch)) = corner else {
                        continue;
                    };
                    if !stretch.has(number, source.vertex_count()) || !holds(&corner.triangle, mid)
                    {
                        continue;
                    }
                    if stretch.slot.is_some() {
                        slot = stretch.slot;
                    } else {
                        in_corner = true;
                        holds_all |= lies_in(&corner.triangle, a, b);
                    }
                }
                if holds_all {
                    continue;
                }
                if last || !in_corner {
                    return Some(slot.unwrap_or(mid));
                }
            }
            let half_bulge = (0.5 * a.bulge.atan()).tan();
            let middle = Vertex::from_vector2(mid, half_bulge);
            pending.push((a.with_bulge(half_bulge), middle));
            pending.push((middle, b));
        }
    }
    None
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
