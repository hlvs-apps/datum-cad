//! A bolt WITHOUT a place of its own: one of its interfaces has no locator, so nothing says where its
//! hole is. It is drawn on the stack's `+Z` axis.
//!
//! What the two parts have is asked instead ([`places`]): every line along `+Z` on which the upper one
//! lets the shank through and carries the head or its washer, and the lower one has a hole. One with a hole of the
//! thread's width comes before one that is merely open (a cable's bore, a shaft's). Where that leaves
//! the axis alone, the bolt is there, and its head sits where the part under it carries it
//! ([`head_over`]): the one place its length, its tool and its drawing are all read from.

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::member_box;
use crate::bearing::{along, bearing_face, bears, lies, Footprint, Lies, Stretch};
use crate::geom::display::FaceSurface;
use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::ir::{Connector, Design};
use crate::mechanism::place;

/// How much wider (mm) than the bolt the footprint of its thread is: a hole drilled to the
/// bolt's very diameter is one too.
const PLAY_MM: f64 = 0.06;

/// How many lines are looked at; of more holes than that some stay unknown.
const MAX_PLACES: usize = 64;

/// A bolt's shank: what of its norm part counts here (mm).
#[derive(Clone, Copy)]
pub(crate) struct Shank {
    pub length: f64,
    pub nominal: f64,
    pub pitch: f64,
    pub head: f64,
    /// How wide what it bears with is: its head, or the washer under that.
    pub bears: f64,
}

impl Shank {
    /// `None`: it has no screw.
    pub(crate) fn of(design: &Design, conn: &Connector) -> Option<Shank> {
        let screw = design.standard_parts.get(conn.fastener()?)?;
        let dimension = |k: &str| screw.dimensions.get(k).map(|q| q.value);
        Some(Shank {
            length: dimension("length")?,
            nominal: dimension("nominal")?,
            pitch: dimension("pitch")?,
            head: dimension("head_diameter")?,
            bears: bears(design, conn).ok()??.outer,
        })
    }

    /// The width of its thread's core.
    pub(crate) fn core(&self) -> f64 {
        self.nominal - 1.25 * self.pitch
    }

    /// Within this width a part has the thread, or a hole for the screw to cut one.
    pub(crate) fn thread(&self) -> f64 {
        self.nominal + PLAY_MM
    }

    /// Less than this of a hole is the floor of one.
    pub(crate) fn least_hole(&self) -> f64 {
        1.5 * self.pitch
    }
}

/// A part of such a bolt: its solid, and from where to where (mm) along `+Z` it reaches.
#[derive(Clone, Copy)]
pub(crate) struct Level {
    pub solid: Handle,
    pub bottom: f64,
    pub top: f64,
}

/// Member `m`, whose placed solid is `solid`, in the stack: by its own height where the design
/// says it, else as measured.
pub(crate) fn level(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    m: usize,
    solid: Option<Handle>,
    backend: &mut impl GeometryBackend,
) -> Option<Level> {
    let solid = solid?;
    let part = graph.parts.get(m)?;
    let known = crate::history::shape_height(design, part.shape);
    let known = known.zip(solved.placement(m).map(|at| at.trans[2]));
    let (bottom, top) = match known {
        Some((height, z)) => (z, z + height),
        None => member_box(backend, solid).map(|b| (b.min[2], b.max[2]))?,
    };
    Some(Level { solid, bottom, top })
}

/// Which of the two parts of a bolt lies over the other, and so carries its head: `[upper, lower]`,
/// each an index.
pub(crate) fn upper_and_lower(parts: [Level; 2]) -> [usize; 2] {
    let at = parts.map(|p| (p.bottom, p.top));
    if at[0] > at[1] {
        [0, 1]
    } else {
        [1, 0]
    }
}

/// A line along `+Z` a bolt can be on.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Place {
    pub at: [f64; 2],
    /// How high (mm) the face its head, or the washer under it, sits on is.
    pub seat: f64,
    /// Whether the lower part has a hole of the thread's width there.
    threaded: bool,
    /// What is measured there of the upper and the lower part: near the line, where that says all.
    pub parts: [Handle; 2],
}

/// Where a bolt can be.
pub(crate) struct Places {
    pub all: Vec<Place>,
    /// Whether these are all there are: not when no holes can be read off either part (two meshes),
    /// nor when there are too many.
    pub complete: bool,
}

/// How high (mm), below `below`, the first hole for the thread of `bolt` begins in a part that is round
/// its line in these stretches: not the last of a hole over its floor, and nothing under one.
pub(crate) fn hole_from(stretches: &[Stretch], bolt: Shank, below: f64) -> Option<f64> {
    let under = || stretches.iter().filter(|s| s.low < below);
    let floor = under().find(|s| s.floor()).map(|s| s.high.min(below));
    let holes = under().take_while(|s| !s.floor()).filter(|s| s.free);
    let mut holes = holes.map(|s| s.high.min(below));
    holes.find(|z| floor.is_none_or(|floor| z - floor > bolt.least_hole()))
}

/// The [`Places`] of the bolt of `conn` through the solid `upper` into the solid `lower`.
pub(crate) fn places(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    [upper, lower]: [Handle; 2],
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Places> {
    let (lines, complete) = lines(backend, [upper, lower], bolt)?;
    let mut all = Vec::new();
    for at in lines {
        all.extend(place_on(design, conn, bolt, [upper, lower], at, backend)?);
    }
    if all.iter().any(|p| p.threaded) {
        all.retain(|p| p.threaded);
    }
    Ok(Places { all, complete })
}

/// The lines along `+Z` on which either of two parts has a round hole that a bolt could be in, the
/// stack's axis first; and whether these are all ([`Places::complete`]).
fn lines(
    backend: &mut impl GeometryBackend,
    [upper, lower]: [Handle; 2],
    bolt: Shank,
) -> GeometryResult<(Vec<[f64; 2]>, bool)> {
    let mut lines = vec![[0.0; 2]];
    let mut complete = false;
    for part in [lower, upper] {
        let Some(holes) = holes(backend, part, bolt)? else {
            continue;
        };
        complete = true;
        for [x, y] in holes {
            if !lines.iter().any(|l| (l[0] - x).hypot(l[1] - y) < 1e-3) {
                lines.push([x, y]);
            }
        }
    }
    complete &= lines.len() <= MAX_PLACES;
    lines.truncate(MAX_PLACES);
    Ok((lines, complete))
}

/// How far round a line a part is looked at, in widths of the bolt's head: all that a bolt meets, its
/// washer too, is well within.
const AROUND: f64 = 4.0;

/// `part` near the line along `+Z` through `at`. (Of a plate with many holes one is much quicker to
/// measure. A mesh is no solid that could be cut, and quick as it is.)
fn near(
    backend: &mut impl GeometryBackend,
    part: Handle,
    at: [f64; 2],
    bolt: Shank,
) -> GeometryResult<Handle> {
    if !backend.mesh_triangles(part)?.is_empty() {
        return Ok(part);
    }
    let bounds = backend.measure_bbox(part)?;
    let across = AROUND * bolt.head;
    let around = backend.box3(across, across, bounds.max[2] - bounds.min[2] + 2.0)?;
    let [x, y] = at.map(|x| x - 0.5 * across);
    let around = backend.translate(around, x, y, bounds.min[2] - 1.0)?;
    backend.intersect(part, around)
}

/// The [`Place`] on the line `at`, where there is one.
fn place_on(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    parts: [Handle; 2],
    at: [f64; 2],
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Option<Place>> {
    let round = |outer: f64| Footprint {
        inner: bolt.core(),
        outer,
    };
    // (Most lines go through material: a ray tells that at once.)
    let below = backend.measure_bbox(parts[0])?.min[2] - 1.0;
    let line = [at[0], at[1], below, 0.0, 0.0, 1.0];
    let hits = backend.ray_hits(parts[0], &[line]).unwrap_or_default();
    if hits.iter().any(|h| !h.is_empty()) {
        return Ok(None);
    }
    let to_axis = Transform::translation(-at[0], -at[1], 0.0);
    let upper_here = near(backend, parts[0], at, bolt)?;
    let upper = place(backend, upper_here, &to_axis)?;
    let everywhere = [f64::NEG_INFINITY, f64::INFINITY];
    let over = along(backend, upper, round(bolt.bears), everywhere)?;
    if over.is_empty() || over.iter().any(|s| !s.free) {
        return Ok(None);
    }
    let lower_here = near(backend, parts[1], at, bolt)?;
    let lower = place(backend, lower_here, &to_axis)?;
    let solids = (Some(lower), upper);
    let seat = bearing_face(design, conn, &Transform::IDENTITY, solids, backend);
    let seat = seat.map_err(GeometryError::new)?;
    let under = seat + conn.washer_thickness(design);
    let below = [f64::NEG_INFINITY, under];
    let thread = along(backend, lower, round(bolt.thread()), below)?;
    let threaded = hole_from(&thread, bolt, under).is_some();
    if threaded {
        return Ok(Some(Place {
            at,
            seat,
            threaded,
            parts: [upper_here, lower_here],
        }));
    }
    // (Its walls may stand farther off.)
    let floor = thread.iter().find(|s| s.floor()).map(|s| s.high);
    let hole = floor.map_or(f64::NEG_INFINITY, |z| z + bolt.least_hole());
    let lower = place(backend, parts[1], &to_axis)?;
    let open = lies(backend, lower, [hole, under])? == Some(Lies::Round);
    Ok(open.then_some(Place {
        at,
        seat,
        threaded,
        parts,
    }))
}

/// The lines of the round holes along `+Z` in `part` that a bolt could be in. `None`: it is a mesh, and
/// has no round faces to read.
fn holes(
    backend: &mut impl GeometryBackend,
    part: Handle,
    bolt: Shank,
) -> GeometryResult<Option<Vec<[f64; 2]>>> {
    if !backend.mesh_triangles(part)?.is_empty() {
        return Ok(None);
    }
    let shown = backend.display_meshes(&[part], &|_| 0.1).pop();
    let shown = shown.ok_or_else(|| GeometryError::new("a part was not meshed"))??;
    // (A wall may be of several faces.)
    let mut walls: Vec<([f64; 2], f64, [[f64; 2]; 2])> = Vec::new();
    for (face, b) in shown.mesh.faces.iter().zip(&shown.boxes) {
        let FaceSurface::Cylinder {
            origin,
            axis,
            radius,
            internal: true,
        } = &face.surface
        else {
            continue;
        };
        let upright = shown.at.apply_dir(*axis)[2].abs() > 1.0 - 1e-9;
        if !upright || !(bolt.core()..=bolt.bears).contains(&(2.0 * radius)) {
            continue;
        }
        let [x, y, _] = shown.at.apply(*origin);
        let same = |w: &&mut ([f64; 2], f64, _)| {
            (w.0[0] - x).hypot(w.0[1] - y) < 1e-6 && (w.1 - radius).abs() < 1e-6
        };
        let [low, high] = [[b.min[0], b.min[1]], [b.max[0], b.max[1]]];
        match walls.iter_mut().find(same) {
            Some((_, _, across)) => {
                for k in 0..2 {
                    across[0][k] = across[0][k].min(low[k]);
                    across[1][k] = across[1][k].max(high[k]);
                }
            }
            None => walls.push(([x, y], *radius, [low, high])),
        }
    }
    // (Not the round corner of a pocket, nor the end of a slot.)
    let whole = |(_, r, [low, high]): &([f64; 2], f64, [[f64; 2]; 2])| {
        (0..2).all(|k| high[k] - low[k] > 1.5 * r)
    };
    Ok(Some(
        walls
            .into_iter()
            .filter(|w| whole(w))
            .map(|w| w.0)
            .collect(),
    ))
}

/// A bolted connector between two members of a solved assembly, with their placed solids.
pub(crate) type Bolted<'a> = (
    (&'a AssemblyGraph, &'a SolveResult),
    &'a Connector,
    ([usize; 2], [Option<Handle>; 2]),
);

/// [`head_on_the_axis`], or `top`, the top of the stack, where that says nothing (or the same, but for
/// the kernel's tolerance).
pub(crate) fn head_over(
    design: &Design,
    bolted: Bolted<'_>,
    top: f64,
    backend: &mut impl GeometryBackend,
) -> f64 {
    let seat = head_on_the_axis(design, bolted, backend);
    seat.filter(|z| (z - top).abs() > 1e-6).unwrap_or(top)
}

/// How high (mm) the head of the bolt of `conn`, or the washer under it, sits, where the stack's axis is
/// the place it is at. `None`: it is somewhere else, or nobody knows.
fn head_on_the_axis(
    design: &Design,
    ((graph, solved), conn, (members, solids)): Bolted<'_>,
    backend: &mut impl GeometryBackend,
) -> Option<f64> {
    let bolt = Shank::of(design, conn)?;
    let mark = backend.arena_mark();
    let mut found = || {
        let mut at = |k: usize| level(design, graph, solved, members[k], solids[k], backend);
        let parts = [at(0)?, at(1)?];
        let solids = upper_and_lower(parts).map(|k| parts[k].solid);
        // (Most have no hole there. One is the place as [`places`] has it when no other is as good.)
        let here = place_on(design, conn, bolt, solids, [0.0; 2], backend).ok()??;
        let (lines, complete) = lines(backend, solids, bolt).ok()?;
        for at in lines.into_iter().skip(1) {
            let other = place_on(design, conn, bolt, solids, at, backend).ok()?;
            if other.is_some_and(|p| p.threaded || !here.threaded) {
                return None;
            }
        }
        complete.then_some(here.seat)
    };
    let seat = found();
    let _ = backend.arena_truncate(mark);
    seat
}
