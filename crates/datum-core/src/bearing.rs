//! What a bolt meets of a part along its line: the material its head or washer comes to rest on,
//! where the part it is screwed into begins, and whether that is round it or beside it.
//!
//! Asked is the material inside a round footprint about the bolt's line: how high it reaches
//! ([`highest`]), and at what heights it closes round the line ([`along`]); and how all of the part lies
//! about the line ([`lies`]). A solid is asked by the kernel: what it shares with a column over that
//! footprint. A mesh (an STL) is no solid a boolean could take; it is read off its triangles, exactly.

mod along;

pub(crate) use along::{along, any_of_triangles, of_triangles, Stretch, ON_THE_LINE};

use crate::assembly::Transform;
use crate::geom::{lower_envelope, GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::ir::{Connector, Design, Envelope, Quantity};
use crate::mechanism::place;

/// How far (mm) the wall of a round hole may stand inside its circle in a mesh, whose facets are
/// chords: a wall that reaches no farther under a head carries nothing.
pub(crate) const CHORD_MM: f64 = 0.02;

/// A mesh rises by more than this (mm) within [`CHORD_MM`] only at a wall.
const WALL_MM: f64 = 0.1;

/// Two measures of one plain face differ by less than this (mm).
const SAME_FACE_MM: f64 = 1e-6;

/// A round footprint about the `+Z` axis: its inner (0: a full disc) and outer diameter (mm).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Footprint {
    pub inner: f64,
    pub outer: f64,
}

/// The highest material (mm) of `body` over the footprint, at most `below`. `None`: there is none.
/// What cannot be measured is an error, never `None`.
pub(crate) fn highest(
    backend: &mut impl GeometryBackend,
    body: Handle,
    footprint: Footprint,
    below: f64,
) -> GeometryResult<Option<f64>> {
    let mesh = backend.mesh_triangles(body)?;
    if mesh.is_empty() {
        return highest_of_solids(backend, body, footprint, below);
    }
    let of_mesh = highest_of_mesh(&mesh, footprint, below);
    let Some(solids) = solids_beside(backend, body, &mesh)? else {
        return Ok(of_mesh);
    };
    let of_solids = highest_of_solids(backend, solids, footprint, below)?;
    Ok(of_mesh.into_iter().chain(of_solids).reduce(f64::max))
}

fn highest_of_solids(
    backend: &mut impl GeometryBackend,
    body: Handle,
    Footprint { inner, outer }: Footprint,
    below: f64,
) -> GeometryResult<Option<f64>> {
    let bounds = backend.measure_bbox(body)?;
    // The column ends beyond the body, so that its own end planes cannot set the height.
    let bottom = bounds.min[2] - 1.0;
    let height = below.min(bounds.max[2] + 1.0) - bottom;
    if height <= 0.0 {
        return Ok(None);
    }
    let height = Quantity::mm(height);
    let column = if inner > 0.0 {
        Envelope::AnnularRing {
            outer_diameter: Quantity::mm(outer),
            bore: Quantity::mm(inner),
            width: height,
        }
    } else {
        Envelope::Cylinder {
            diameter: Quantity::mm(outer),
            height,
        }
    };
    let column = lower_envelope(&column, backend)?;
    let column = backend.translate(column, 0.0, 0.0, bottom)?;
    let Some(shared) = shared_with(backend, body, column)? else {
        return Ok(None);
    };
    Ok(Some(backend.measure_bbox_tight(shared)?.max[2]))
}

/// What of `body` is no part of its `mesh`. `None`: nothing.
fn solids_beside(
    backend: &mut impl GeometryBackend,
    body: Handle,
    mesh: &[[[f64; 3]; 3]],
) -> GeometryResult<Option<Handle>> {
    if mesh.is_empty() {
        return Ok(Some(body));
    }
    if backend.face_count(body)? == mesh.len() {
        return Ok(None);
    }
    let solids = backend.solids_of(body)?;
    backend.compound(&solids).map(Some)
}

/// What `body` has inside `column`. `None`: nothing.
fn shared_with(
    backend: &mut impl GeometryBackend,
    body: Handle,
    column: Handle,
) -> GeometryResult<Option<Handle>> {
    let shared = backend.intersect(body, column)?;
    let volume = backend.volume(shared)?;
    if !volume.is_finite() {
        return Err(GeometryError::new(
            "the material round a bolt's line has no finite volume",
        ));
    }
    Ok((volume > 0.0).then_some(shared))
}

/// How material lies about the `+Z` axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Lies {
    /// Round it: it is on every side, or on both sides of every line through it (a slot).
    Round,
    /// Beside it: a plane through the axis has all of it on one side.
    Aside,
}

/// How the material of `body` lies about the `+Z` axis, however far away, between the heights `low` and
/// `high` (mm). `None`: there is none.
pub(crate) fn lies(
    backend: &mut impl GeometryBackend,
    body: Handle,
    [low, high]: [f64; 2],
) -> GeometryResult<Option<Lies>> {
    let bounds = backend.measure_bbox(body)?;
    let [low, high] = [low.max(bounds.min[2] - 1.0), high.min(bounds.max[2] + 1.0)];
    if high - low <= 1e-6 {
        return Ok(None);
    }
    let mesh = backend.mesh_triangles(body)?;
    let mut points = seen_between(&mesh, [low, high]);
    let solids = solids_in(backend, body, &mesh, None, [low, high])?;
    points.extend(solids.cut.into_iter().flatten().map(|p| [p[0], p[1]]));
    points.extend(seen_between(&solids.whole, [low, high]));
    Ok(round(&points))
}

/// The surface of solids, in triangles.
#[derive(Default)]
struct Shown {
    /// Of what is there.
    cut: Vec<[[f64; 3]; 3]>,
    /// Of all of them, and nothing cut: the kernel makes no triangles of some pieces.
    whole: Vec<[[f64; 3]; 3]>,
    /// How far (mm) the faces may be from those, where that is more than a piece's would be.
    off: f64,
}

/// What the solids of `body` beside its `mesh` have between the heights `low` and `high` and within the diameter
/// `outer` (`None`: however far away).
fn solids_in(
    backend: &mut impl GeometryBackend,
    body: Handle,
    mesh: &[[[f64; 3]; 3]],
    outer: Option<f64>,
    [low, high]: [f64; 2],
) -> GeometryResult<Shown> {
    let Some(solids) = solids_beside(backend, body, mesh)? else {
        return Ok(Shown::default());
    };
    let height = high - low;
    let column = match outer {
        Some(d) => {
            let column = backend.cylinder(d, height)?;
            backend.translate(column, 0.0, 0.0, low)?
        }
        None => {
            let bounds = backend.measure_bbox(solids)?;
            let [x, y] = [0, 1].map(|k| bounds.max[k] - bounds.min[k] + 2.0);
            let slab = backend.box3(x, y, height)?;
            backend.translate(slab, bounds.min[0] - 1.0, bounds.min[1] - 1.0, low)?
        }
    };
    let Some(shared) = shared_with(backend, solids, column)? else {
        return Ok(Shown::default());
    };
    let mut shown = Shown::default();
    if let Some(cut) = backend.collision_mesh(shared) {
        shown.cut = cut.triangles(&Transform::IDENTITY);
    } else {
        let (whole, off) = match backend.collision_mesh(solids) {
            Some(whole) => (whole, 0.0),
            None => {
                let coarse = backend.coarse_mesh(solids).ok_or_else(|| {
                    GeometryError::new("the material round a bolt's line could not be meshed")
                })?;
                let off = coarse.mesh.deviation;
                (coarse, off)
            }
        };
        (shown.whole, shown.off) = (whole.triangles(&Transform::IDENTITY), off);
    }
    Ok(shown)
}

/// The surface of a whole part in triangles.
pub(crate) fn in_triangles(
    backend: &mut impl GeometryBackend,
    part: Handle,
) -> GeometryResult<Vec<[[f64; 3]; 3]>> {
    if let Some(shown) = backend.collision_mesh(part) {
        return Ok(shown.triangles(&Transform::IDENTITY));
    }
    // (There is none of a part with a surface that is hard to bound.)
    let shown = backend.display_meshes(&[part], &|_| 0.5 * CHORD_MM).pop();
    let shown = shown.ok_or_else(|| GeometryError::new("a part was not meshed"))??;
    let corners = shown.mesh.positions.iter();
    let corners: Vec<[f64; 3]> = corners.map(|p| shown.at.apply(p.map(f64::from))).collect();
    let each = shown.mesh.tris.iter();
    let each = each.map(|t| {
        let [a, b, c] = t.map(|k| corners.get(k as usize).copied());
        Some([a?, b?, c?])
    });
    let all: Option<Vec<[[f64; 3]; 3]>> = each.collect();
    all.ok_or_else(|| GeometryError::new("the mesh of a part is broken"))
}

/// [`Lies`] of the pieces these `points` are the corners of, none of which reaches half round the
/// axis: beside it when all of them are within half a turn.
pub(crate) fn round(points: &[[f64; 2]]) -> Option<Lies> {
    Some(match widest_gap(points)? >= std::f64::consts::PI - 1e-6 {
        true => Lies::Aside,
        false => Lies::Round,
    })
}

/// The widest angle about the axis with none of these `points` in it: from where on and how wide (radians).
fn widest(points: &[[f64; 2]]) -> Option<[f64; 2]> {
    let off = points.iter().filter(|p| p[0].hypot(p[1]) > 1e-9);
    let mut turns: Vec<f64> = off.map(|p| p[1].atan2(p[0])).collect();
    turns.sort_by(f64::total_cmp);
    let (first, last) = (*turns.first()?, *turns.last()?);
    let gaps = turns.windows(2).map(|w| [w[0], w[1] - w[0]]);
    let over_the_end = [last, first + std::f64::consts::TAU - last];
    gaps.chain([over_the_end])
        .max_by(|a, b| a[1].total_cmp(&b[1]))
}

/// How wide [`widest`] is.
pub(crate) fn widest_gap(points: &[[f64; 2]]) -> Option<f64> {
    widest(points).map(|gap| gap[1])
}

/// Where the middle of [`widest`] is, seen from the axis (its length: 1).
pub(crate) fn widest_open(points: &[[f64; 2]]) -> Option<[f64; 2]> {
    let [from, wide] = widest(points)?;
    let (sin, cos) = (from + 0.5 * wide).sin_cos();
    Some([cos, sin])
}

/// The corners, seen along the axis, of what these triangles have between the two heights.
pub(crate) fn seen_between(mesh: &[[[f64; 3]; 3]], heights: [f64; 2]) -> Vec<[f64; 2]> {
    let mut points = Vec::new();
    for t in mesh {
        points_of_triangle(t, heights, &mut points);
    }
    points
}

/// The corners, seen along the axis, of what triangle `t` has between the two heights. (Of a piece that
/// the axis goes through, points on every side of it.)
fn points_of_triangle(t: &[[f64; 3]; 3], [low, high]: [f64; 2], points: &mut Vec<[f64; 2]>) {
    let part = clipped(&clipped(t, high, 1.0), low, -1.0);
    points.extend(part.iter().map(|p| [p[0], p[1]]));
    if part.len() > 2 && over(t, [0.0; 2]).is_some_and(|z| (low..=high).contains(&z)) {
        points.extend([[1.0, 0.0], [-0.5, 0.75], [-0.5, -0.75]]);
    }
}

/// The polygon's part at heights up to `limit` (`side` 1), or from it on (-1).
pub(crate) fn clipped(polygon: &[[f64; 3]], limit: f64, side: f64) -> Vec<[f64; 3]> {
    let keeps = |p: [f64; 3]| side * (limit - p[2]) >= 0.0;
    let mut part = Vec::with_capacity(polygon.len() + 1);
    for (k, &p) in polygon.iter().enumerate() {
        let q = polygon[(k + 1) % polygon.len()];
        if keeps(p) {
            part.push(p);
        }
        if keeps(p) != keeps(q) {
            let s = (limit - p[2]) / (q[2] - p[2]);
            part.push([p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1]), limit]);
        }
    }
    part
}

/// Where (0: at `p`, 1: at `q`) the line from `p` to `q`, seen along the axis, crosses the circle of
/// this radius.
pub(crate) fn crossings(p: [f64; 3], q: [f64; 3], radius: f64) -> [Option<f64>; 2] {
    let d = [q[0] - p[0], q[1] - p[1]];
    let (a, b) = (dot(d, d), dot([p[0], p[1]], d));
    let under_root = b * b - a * (dot([p[0], p[1]], [p[0], p[1]]) - radius * radius);
    if a <= 0.0 || radius <= 0.0 || !radius.is_finite() || under_root < 0.0 {
        return [None; 2];
    }
    [-1.0, 1.0].map(|sign| {
        let s = (sign * under_root.sqrt() - b) / a;
        (0.0..=1.0).contains(&s).then_some(s)
    })
}

/// [`highest`] of the triangles of a mesh. A round wall just outside the footprint does not count,
/// though its chords stand a little inside ([`CHORD_MM`]).
pub(crate) fn highest_of_mesh(
    mesh: &[[[f64; 3]; 3]],
    footprint: Footprint,
    below: f64,
) -> Option<f64> {
    let full = highest_of_all(mesh, footprint, below)?;
    let within = Footprint {
        outer: footprint.outer - 2.0 * CHORD_MM,
        ..footprint
    };
    match highest_of_all(mesh, within, below) {
        Some(z) if full - z <= WALL_MM => Some(full),
        within => within,
    }
}

/// [`highest_of_mesh`] with every wall that is in the footprint or touches it.
pub(crate) fn highest_of_all(
    mesh: &[[[f64; 3]; 3]],
    footprint: Footprint,
    below: f64,
) -> Option<f64> {
    let each = mesh
        .iter()
        .filter_map(|t| highest_of_triangle(t, footprint, below));
    each.map(|p| p[2]).reduce(f64::max)
}

/// The highest point (mm) of triangle `t` over the footprint and not over `below`.
fn highest_of_triangle(t: &[[f64; 3]; 3], footprint: Footprint, below: f64) -> Option<[f64; 3]> {
    let [inner, outer] = [footprint.inner, footprint.outer].map(|d| 0.5 * d);
    // What of it is not over `below`: up to four corners.
    let part = clipped(t, below, 1.0);
    let mut found: Option<[f64; 3]> = None;
    let mut see = |p: [f64; 3]| {
        if found.is_none_or(|f| p[2] > f[2]) {
            found = Some(p);
        }
    };
    // Along an edge the height is linear, so it is highest at an end or where the edge crosses
    // one of the two circles.
    for (k, &p) in part.iter().enumerate() {
        let q = part[(k + 1) % part.len()];
        let from_axis = dot([p[0], p[1]], [p[0], p[1]]);
        if (inner * inner..=outer * outer).contains(&from_axis) {
            see(p);
        }
        for s in [inner, outer]
            .into_iter()
            .flat_map(|r| crossings(p, q, r))
            .flatten()
        {
            see(std::array::from_fn(|k| p[k] + s * (q[k] - p[k])));
        }
    }
    // Inside the triangle it is highest where the outer circle lies farthest uphill.
    if let Some((on_the_axis, slope)) = plane(t) {
        let steep = dot(slope, slope).sqrt();
        let uphill = if steep > 0.0 {
            slope.map(|x| x / steep)
        } else {
            [1.0, 0.0]
        };
        let at = uphill.map(|x| x * outer);
        let z = on_the_axis + steep * outer;
        if z <= below && over(t, at).is_some() {
            see([at[0], at[1], z]);
        }
    }
    found
}

/// Twice the area of `t` seen from above: negative when it looks down.
fn area(t: &[[f64; 3]; 3]) -> f64 {
    let [u, v] = [1, 2].map(|k| [t[k][0] - t[0][0], t[k][1] - t[0][1]]);
    u[0] * v[1] - u[1] * v[0]
}

/// The plane of `t`: how high it is on the axis, and its slope. `None`: it is upright.
fn plane(t: &[[f64; 3]; 3]) -> Option<(f64, [f64; 2])> {
    let [u, v] = [1, 2].map(|k| -> [f64; 3] { std::array::from_fn(|i| t[k][i] - t[0][i]) });
    let area = area(t);
    let slope = [
        (u[2] * v[1] - u[1] * v[2]) / area,
        (u[0] * v[2] - u[2] * v[0]) / area,
    ];
    let z = t[0][2] - dot(slope, [t[0][0], t[0][1]]);
    (area != 0.0 && z.is_finite()).then_some((z, slope))
}

/// How high `t` is at the point `at`, seen along the axis. `None`: it is not there.
pub(crate) fn over(t: &[[f64; 3]; 3], at: [f64; 2]) -> Option<f64> {
    let whole = area(t);
    let at = [at[0], at[1], 0.0];
    let shares = [0, 1, 2].map(|k| area(&[at, t[(k + 1) % 3], t[(k + 2) % 3]]) / whole);
    let inside = whole != 0.0 && shares.iter().all(|s| *s >= 0.0);
    inside.then(|| (0..3).map(|k| shares[k] * t[k][2]).sum())
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// The ring under a bolt's head.
fn under_head(design: &Design, conn: &Connector) -> Option<Footprint> {
    let screw = design.standard_parts.get(conn.fastener()?)?;
    let dimension = |k: &str| screw.dimensions.get(k).map(|q| q.value);
    Some(Footprint {
        inner: dimension("nominal")?,
        outer: dimension("head_diameter")?,
    })
}

/// What the bolt of `conn` bears with: the ring of its washer, else the one under its head.
pub(crate) fn bears(design: &Design, conn: &Connector) -> Result<Option<Footprint>, String> {
    let Some(washer) = conn.washer() else {
        return Ok(under_head(design, conn));
    };
    let washer = design.standard_parts.get(washer);
    match &washer.ok_or("its washer is missing")?.envelope {
        Envelope::AnnularRing {
            outer_diameter,
            bore,
            ..
        } => Ok(Some(Footprint {
            inner: bore.value,
            outer: outer_diameter.value,
        })),
        _ => Err("the head washer has no annular envelope".into()),
    }
}

/// How far out along the `+Z` of the frame `w`, which stands on its line, a bolt's head — or the washer
/// under it — bears on the clamped part (mm): the outermost material under its bearing annulus, so a
/// head in a counterbore sits in it. A head with no material under it (a hole wider than the head) keeps
/// the part's outermost face. `into`, `clamped`: the placed solids of the part it is screwed into, where
/// that is known, and of the one under its head.
///
/// A roof of the part over the bolt may let the head and its tool through, but not the washer.
/// The washer lies under it, brought in from the side, when the bolt would not get to the other part
/// from the top.
pub(crate) fn bearing_face(
    design: &Design,
    conn: &Connector,
    w: &Transform,
    (into, clamped): (Option<Handle>, Handle),
    backend: &mut impl GeometryBackend,
) -> Result<f64, String> {
    let ring = bears(design, conn)?;
    let of = |e: GeometryError| e.message;
    let mut placed = |h: Handle| place(backend, h, &w.inverse()).map_err(of);
    let (into, clamped) = (into.map(&mut placed).transpose()?, placed(clamped)?);
    let top = backend.measure_bbox(clamped).map_err(of)?.max[2];
    let seat = match ring.filter(|_| conn.washer().is_some()) {
        Some(ring) => washer_seat(&Washer::of(design, conn, ring), |part, within, below| {
            let part = match part {
                Of::Clamped => return highest(backend, clamped, within, below),
                Of::Into => into,
            };
            let Some(into) = part else { return Ok(None) };
            Ok(Some(match highest(backend, into, within, below)? {
                Some(z) => z,
                None => backend.measure_bbox(into)?.max[2],
            }))
        })
        .map_err(of)?
        .ok_or("no clamped material under the washer's bearing annulus")?,
        None => {
            let under = ring.map(|f| highest(backend, clamped, f, f64::INFINITY));
            // (The two measures of a plain outer face agree to the kernel's tolerance.)
            let under = under.transpose().map_err(of)?.flatten();
            under.filter(|&z| z < top - SAME_FACE_MM).unwrap_or(top)
        }
    };
    if seat.is_finite() {
        Ok(seat)
    } else {
        Err("the clamped part's extent is not finite".into())
    }
}

/// One of the two parts a bolt holds: the one under its head, or the one it is screwed into.
pub(crate) enum Of {
    Clamped,
    Into,
}

/// A washer and the bolt in it, as far as that says where the washer lies.
#[derive(Clone, Copy)]
pub(crate) struct Washer {
    pub ring: Footprint,
    pub thick: f64,
    /// The ring under the bolt's head, its height and the bolt's length. `None`: it has no such.
    pub head: Option<Footprint>,
    pub head_height: f64,
    pub length: Option<f64>,
}

impl Washer {
    pub(crate) fn of(design: &Design, conn: &Connector, ring: Footprint) -> Washer {
        let screw = conn.fastener().and_then(|i| design.standard_parts.get(i));
        let dimension = |k: &str| screw?.dimensions.get(k).map(|q| q.value);
        Washer {
            ring,
            thick: conn.washer_thickness(design),
            head: under_head(design, conn),
            head_height: dimension("head_height").unwrap_or(0.0),
            length: dimension("length"),
        }
    }
}

/// [`bearing_face`] of a washer, the two parts in the bolt's frame. `None`: there is nothing under it.
/// `highest`: [`highest`] of one of them, and the top of the one it is screwed into where that has nothing
/// there (`None`: nobody knows that one).
pub(crate) fn washer_seat(
    washer: &Washer,
    mut highest: impl FnMut(Of, Footprint, f64) -> GeometryResult<Option<f64>>,
) -> GeometryResult<Option<f64>> {
    let ring = washer.ring;
    let Some(on_top) = highest(Of::Clamped, ring, f64::INFINITY)? else {
        return Ok(None);
    };
    let Some(head) = washer.head else {
        return Ok(Some(on_top));
    };
    let under = highest(Of::Clamped, head, f64::INFINITY)?;
    let Some(under) = under.filter(|&z| z < on_top - SAME_FACE_MM) else {
        return Ok(Some(on_top));
    };
    // Where the other part begins there: on the plane of the frame, where nobody knows it.
    let disc = Footprint { inner: 0.0, ..head };
    let begins = highest(Of::Into, disc, under)?.unwrap_or(0.0);
    let reaches = |seat: f64| {
        let tip = |length: f64| seat + washer.thick - length;
        washer.length.is_none_or(|l| tip(l) < begins)
    };
    if reaches(on_top) || !reaches(under) {
        return Ok(Some(on_top));
    }
    let room = washer.thick + washer.head_height;
    let over = highest(Of::Clamped, ring, under + room)?;
    let fits = over.is_none_or(|z| z <= under + SAME_FACE_MM);
    Ok(Some(if fits { under } else { on_top }))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=the highest point of a triangle over a ring or a disc is exact: no point of
    // it there is higher, and there is one as high, wherever the two circles cut it;
    // fails_when=an edge's crossing, a corner or the outer circle's uphill point is left out, or one
    // that does not lie on the triangle is taken; why_new=seats on an STL are read off its triangles;
    // seam=none; no_claim=what the kernel does with a mesh.
    #[test]
    fn the_highest_point_of_a_triangle_is_exact() {
        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        let mut random = |size: f64| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            ((state >> 11) as f64 / (1_u64 << 53) as f64 - 0.5) * 2.0 * size
        };
        let footprint = Footprint {
            inner: 3.0,
            outer: 5.5,
        };
        let mut met = [0; 2];
        for case in 0..1500 {
            let size = [1.5, 4.0, 40.0][case % 3];
            let middle = [random(3.0), random(3.0)];
            let mut t = [[0.0; 3]; 3].map(|_| {
                let [x, y] = middle.map(|m| m + random(size));
                [x, y, random(2.0)]
            });
            // (Flat ones, upright ones and any.)
            match case % 5 {
                0 => t[1][2] = t[0][2],
                1 => (t[0][2], t[1][2], t[2][2]) = (0.5, 0.5, 0.5),
                2 => (0..2).for_each(|k| t[2][k] = 0.5 * (t[0][k] + t[1][k])),
                _ => {}
            }
            let below = if case % 7 == 0 { 0.5 } else { f64::INFINITY };
            let found = highest_of_triangle(&t, footprint, below);
            // A fine net of its points.
            let n = 80;
            let mut seen: Option<f64> = None;
            for i in 0..=n {
                for j in 0..=n - i {
                    let (a, b) = (f64::from(i) / f64::from(n), f64::from(j) / f64::from(n));
                    let p: [f64; 3] = std::array::from_fn(|k| {
                        t[0][k] + a * (t[1][k] - t[0][k]) + b * (t[2][k] - t[0][k])
                    });
                    let r = p[0].hypot(p[1]);
                    if (1.5..=2.75).contains(&r) && p[2] <= below {
                        seen = Some(seen.map_or(p[2], |z: f64| z.max(p[2])));
                    }
                }
            }
            let Some(p) = found else {
                assert_eq!(seen, None, "{t:?}: nothing found");
                met[0] += 1;
                continue;
            };
            assert!(
                seen.is_none_or(|z| z <= p[2] + 1e-9),
                "{t:?}: {p:?}, {seen:?}"
            );
            met[1] += 1;
            // It is there: on the triangle, over the ring and not over `below`.
            let r = p[0].hypot(p[1]);
            let over = (1.5 - 1e-9..=2.75 + 1e-9).contains(&r) && p[2] <= below + 1e-9;
            let [u, v, w] = [
                std::array::from_fn(|k| t[1][k] - t[0][k]),
                std::array::from_fn(|k| t[2][k] - t[0][k]),
                std::array::from_fn(|k| p[k] - t[0][k]),
            ];
            let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
            let (uu, uv, vv) = (dot(u, u), dot(u, v), dot(v, v));
            let whole = uu * vv - uv * uv;
            let a = (vv * dot(u, w) - uv * dot(v, w)) / whole;
            let b = (uu * dot(v, w) - uv * dot(u, w)) / whole;
            let off: [f64; 3] = std::array::from_fn(|k| w[k] - a * u[k] - b * v[k]);
            let on = a.min(b).min(1.0 - a - b) >= -1e-7 && dot(off, off).sqrt() < 1e-7;
            assert!(over && on, "{t:?}: {p:?} is not there");
        }
        assert!(met.iter().all(|&n| n > 100), "{met:?}");
    }
}
