//! Whether a bolt gets as far as the part it is screwed into, from where its head comes to rest.
//!
//! A bolt that ends before that part begins holds nothing, whatever the order: it is no
//! hardware that could go in. Where the part begins is measured on the part, not read off the
//! mate frame, whose origin a design may put anywhere on the bolt's line (at the bottom of the
//! hole, say). The thread is the part's material within the bolt's own width. A hole wider than
//! that may hold a nut or an insert nobody modelled, so there the bolt only has to get into the
//! hole: past its mouth, and not still inside the part under its head.

use super::{InsertionOrder, OrderOutcome, StuckHardware};
use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::member_box;
use crate::bearing::{highest, Footprint};
use crate::geom::display::FaceSurface;
use crate::geom::{GeometryBackend, GeometryResult, Handle};
use crate::ir::{Connector, Design, StandardPart};

/// Less than this (mm) of a bolt in its part is none.
const LEAST_MM: f64 = 1e-4;

/// How much wider (mm) than the bolt the footprint of its thread is: a hole drilled to the
/// bolt's very diameter is one too.
const PLAY_MM: f64 = 0.06;

/// How thick and how long (mm) the piece of a bolt's line at its tip is whose surroundings are
/// measured.
const TIP_MM: f64 = 0.01;

/// How far a bolt gets into the part it is screwed into.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Reach {
    /// So far (mm).
    Engaged(f64),
    /// Not at all: how long it is under its head, how far it is from there to that part
    /// (`None`: it ends inside the part under its head), and which of its two members that is.
    Short {
        length: f64,
        needed: Option<f64>,
        to: usize,
    },
    /// Not at all, as the part under its head has no hole for it on the way.
    NoHole,
    /// Not at all, as it stands beside the part it is screwed into.
    Beside,
    /// Not known: why.
    Unknown(String),
}

/// That the bolt `name` finds no hole in the part `who`, in words.
pub(super) fn no_hole(name: &str, who: &str) -> String {
    format!(
        "`{name}` cannot be put in: {who} has no hole for its shank there, or not one long and \
         wide enough"
    )
}

/// What is wrong with a bolt, and the member in its way.
pub(super) type Wrong = (Option<usize>, String);

impl Reach {
    /// What is wrong with the bolt `name` that holds `members`, when it does not get to the one it
    /// is screwed into.
    pub(super) fn refused(
        &self,
        name: &str,
        members: [usize; 2],
        names: &[String],
    ) -> Option<Wrong> {
        let called = |m: usize| crate::assembly::member_in_words(names, m);
        let (length, needed, to) = match self {
            Reach::Short { length, needed, to } => (length, needed, to),
            Reach::NoHole => return Some((Some(members[1]), no_hole(name, &called(members[1])))),
            Reach::Beside => {
                let into = called(members[0]);
                return Some((
                    None,
                    format!("`{name}` passes beside {into}, and meets no thread"),
                ));
            }
            Reach::Engaged(_) | Reach::Unknown(_) => return None,
        };
        let [into, clamped] = [members[*to], members[1 - to]].map(called);
        let length = crate::mounting::fmt(*length);
        let why = match needed {
            Some(needed) => format!(
                "`{name}` does not reach its thread: it is {length} mm long, and its head comes to \
                 rest on {clamped} {} mm from where {into} begins",
                crate::mounting::fmt(*needed)
            ),
            None => format!(
                "`{name}` does not reach its thread: it is {length} mm long and ends inside \
                 {clamped}, before it gets to {into}"
            ),
        };
        Some((None, why))
    }

    /// Why the bolt `name` is not shown to be long enough, when that is not known.
    pub(super) fn unknown(&self, name: &str) -> Option<String> {
        match self {
            Reach::Unknown(why) => {
                Some(format!("`{name}` is not shown to reach its thread: {why}"))
            }
            _ => None,
        }
    }
}

/// No order, for the bolts `stuck` that are too short for any.
pub(super) fn no_order(stuck: Vec<StuckHardware>) -> InsertionOrder {
    let why: Vec<&str> = stuck.iter().map(|s| s.why.as_str()).collect();
    InsertionOrder {
        outcome: OrderOutcome::Blocked,
        order: vec![0],
        detail: format!("no insertion order: {}", why.join("; ")),
        stuck_hardware: stuck,
        ..Default::default()
    }
}

/// A bolt's shank: what of its norm part counts here (mm).
#[derive(Clone, Copy)]
struct Shank {
    length: f64,
    nominal: f64,
    pitch: f64,
    head: f64,
}

impl Shank {
    /// The width of its thread's core.
    fn core(&self) -> f64 {
        self.nominal - 1.25 * self.pitch
    }
}

fn shank(screw: &StandardPart) -> Option<Shank> {
    let dimension = |k: &str| screw.dimensions.get(k).map(|q| q.value);
    Some(Shank {
        length: dimension("length")?,
        nominal: dimension("nominal")?,
        pitch: dimension("pitch")?,
        head: dimension("head_diameter")?,
    })
}

/// The [`Reach`] of a bolt with a place of its own: it stands on the line of the mate frame `w`
/// with its tip at `tip` ([`crate::assembly_export::fastener_pose`]), screwed into the placed
/// solid `into`, its head on `clamped`.
pub(super) fn located(
    screw: &StandardPart,
    w: &Transform,
    tip: [f64; 3],
    (into, clamped): (Handle, Handle),
    backend: &mut impl GeometryBackend,
) -> Reach {
    let Some(shank) = shank(screw) else {
        return Reach::Unknown("it is no screw".into());
    };
    let axis = w.z_axis();
    let tip: f64 = (0..3).map(|k| (tip[k] - w.trans[k]) * axis[k]).sum();
    let mark = backend.arena_mark();
    let found = measured(shank, w, tip, [into, clamped], backend);
    let _ = backend.arena_truncate(mark);
    found.unwrap_or_else(|e| {
        Reach::Unknown(format!(
            "where the part it is screwed into begins could not be measured: {}",
            e.message
        ))
    })
}

fn measured(
    bolt: Shank,
    w: &Transform,
    tip: f64,
    [into, clamped]: [Handle; 2],
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Reach> {
    let into = crate::mechanism::place(backend, into, &w.inverse())?;
    let under_head = tip + bolt.length;
    let disc = |outer: f64| Footprint { inner: 0.0, outer };
    // (A frame on the face the thread begins at is not off it by the kernel's noise.)
    let level = |z: f64| if z.abs() < 1e-6 { 0.0 } else { z };
    let top = |backend: &mut _, outer: f64| {
        highest(backend, into, disc(outer), under_head).map(|z| z.map(level))
    };
    let thread = top(backend, bolt.nominal + PLAY_MM)?;
    if let Some(z) = thread.filter(|z| z - tip > LEAST_MM) {
        return Ok(Reach::Engaged((z - tip).min(bolt.length)));
    }
    let core = bolt.core();
    let clamped = crate::mechanism::place(backend, clamped, &w.inverse())?;
    let short = |backend: &mut _, needed| -> GeometryResult<Reach> {
        // (Not for its length alone, when there is no hole for it under its head.)
        let solid = highest(backend, clamped, disc(core), under_head)?;
        if solid.is_some_and(|z| z > tip) {
            return Ok(Reach::NoHole);
        }
        Ok(Reach::Short {
            length: bolt.length,
            needed,
            to: 0,
        })
    };
    // It meets nothing it could be screwed into: the hole is wider, or the bolt ends before it.
    let Some(mouth) = top(backend, bolt.head)? else {
        let bounds = backend.measure_bbox(into)?;
        let half = 0.5 * bolt.head;
        let beside = (0..2).any(|k| bounds.min[k] > half || bounds.max[k] < -half);
        return Ok(match beside {
            true => Reach::Beside,
            false => Reach::Unknown(
                "the part it is screwed into has no material within the width of its head there"
                    .into(),
            ),
        });
    };
    if mouth - tip <= LEAST_MM {
        return short(backend, Some(under_head - mouth));
    }
    // What there is farther in: a hole of the bolt's width, or only the floor of this one?
    let thread = match thread {
        Some(z) => {
            let floor = top(backend, core)?;
            Some(z).filter(|z| floor.is_none_or(|floor| z - floor > 1.5 * bolt.pitch))
        }
        None => None,
    };
    // In a wide hole, or still inside a part that reaches into it? The nearer wall is the one.
    let beside = highest(backend, clamped, disc(bolt.head), tip + TIP_MM)?;
    if beside.is_some_and(|z| z > tip) {
        let end = backend.cylinder(TIP_MM, TIP_MM)?;
        let end = backend.translate(end, 0.0, 0.0, tip)?;
        if backend.separation(end, clamped)? < backend.separation(end, into)? {
            return short(backend, thread.map(|z| under_head - z));
        }
    }
    if let Some(z) = thread {
        return Ok(Reach::Unknown(format!(
            "it ends in a hole wider than its thread, {} mm before the one of its width",
            crate::mounting::fmt(tip - z)
        )));
    }
    Ok(Reach::Engaged((mouth - tip).min(bolt.length)))
}

/// A part of a bolt without a place of its own: its solid, and from where to where (mm) along `+Z`
/// it reaches.
#[derive(Clone, Copy)]
pub(super) struct Level {
    solid: Handle,
    bottom: f64,
    top: f64,
}

/// Member `m`, whose placed solid is `solid`, in the stack: by its own height where the design
/// says it, else as measured.
pub(super) fn level(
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

/// The [`Reach`] of the bolt of `conn`, which has no place of its own, its head on the upper one of
/// its two `parts`. It has to get out of that one, and to the other. The bolt stands on the stack's
/// axis: where both parts have a hole for it there, it is measured there. Where they have not,
/// nobody knows how thick the upper part is at its hole, and it is only known to be long enough, or
/// too short, when it is so wherever that is.
pub(super) fn stacked(
    design: &Design,
    conn: &Connector,
    parts: [Option<Level>; 2],
    backend: &mut impl GeometryBackend,
) -> Reach {
    let screw = conn.fastener().and_then(|i| design.standard_parts.get(i));
    let Some(bolt) = screw.and_then(shank) else {
        return Reach::Unknown("it is no screw".into());
    };
    let (length, washer) = (bolt.length, conn.washer_thickness(design));
    let [Some(a), Some(b)] = parts else {
        return Reach::Unknown("the parts it holds could not be measured".into());
    };
    let (upper, lower, to) = if (a.bottom, a.top) > (b.bottom, b.top) {
        (a, b, 1)
    } else {
        (b, a, 0)
    };
    let whole = upper.top - upper.bottom.min(lower.top) + washer;
    if length - whole > LEAST_MM {
        return Reach::Engaged(length - whole);
    }
    let mark = backend.arena_mark();
    let found = on_the_axis(design, conn, bolt, [lower.solid, upper.solid], backend);
    let _ = backend.arena_truncate(mark);
    match found {
        Ok(Some(Reach::Short { length, needed, .. })) => {
            return Reach::Short { length, needed, to }
        }
        Ok(Some(found)) => return found,
        Ok(None) | Err(_) => {}
    }
    let Some(depth) = depth_of_recesses(backend, upper) else {
        return Reach::Unknown("the part under its head could not be measured".into());
    };
    // (Its head sits no lower than the lowest face that carries one, and the other part begins no
    // higher than its top.)
    if upper.top - depth + washer - lower.top - length >= -LEAST_MM {
        return Reach::Short {
            length,
            needed: Some(whole),
            to,
        };
    }
    let [length, whole] = [length, whole].map(crate::mounting::fmt);
    Reach::Unknown(format!(
        "it is {length} mm long, its head may sit up to {whole} mm from where the other part \
         begins, and where its hole is is not known: give both its interfaces a locator"
    ))
}

/// The [`Reach`] of the bolt of `conn` on the stack's axis, through the upper part `clamped` into
/// the lower one `into`. `None`: they have no hole for it there, so it is somewhere else.
fn on_the_axis(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    [into, clamped]: [Handle; 2],
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Option<Reach>> {
    let w = Transform::IDENTITY;
    let disc = |outer: f64| Footprint { inner: 0.0, outer };
    let under_head = Footprint {
        inner: bolt.nominal,
        outer: bolt.head,
    };
    let everywhere = f64::INFINITY;
    let through = highest(backend, clamped, disc(bolt.core()), everywhere)?.is_none();
    if !through || highest(backend, clamped, under_head, everywhere)?.is_none() {
        return Ok(None);
    }
    let seat = crate::bearing::bearing_face(design, conn, &w, clamped, backend);
    let seat = seat.map_err(crate::geom::GeometryError::new)?;
    let under = seat + conn.washer_thickness(design);
    let mouth = highest(backend, into, disc(bolt.head), under)?;
    let floor = highest(backend, into, disc(bolt.core()), under)?;
    let hole = |mouth: f64| floor.is_none_or(|floor| mouth - floor > 1.5 * bolt.pitch);
    if !mouth.is_some_and(hole) {
        return Ok(None);
    }
    measured(bolt, &w, under - bolt.length, [into, clamped], backend).map(Some)
}

/// How far (mm) below its top a part has a face that looks up: a head may sit there.
fn depth_of_recesses(
    backend: &mut impl GeometryBackend,
    Level { solid, top, .. }: Level,
) -> Option<f64> {
    let shown = backend.display_meshes(&[solid], &|_| 0.1).pop()?.ok()?;
    let looks_up = |surface: &FaceSurface| match surface {
        FaceSurface::Plane { normal, .. } => shown.at.apply_dir(*normal)[2] > 1e-9,
        FaceSurface::Cylinder { axis, .. } => shown.at.apply_dir(*axis)[2].abs() < 1.0 - 1e-9,
        // (One on the bolt's line looks to the side it narrows to, as a hole to the other.)
        FaceSurface::Cone {
            axis,
            semi_angle,
            internal,
            ..
        } => {
            let up = shown.at.apply_dir(*axis)[2];
            up.abs() < 1.0 - 1e-9 || (up * semi_angle < 0.0) != *internal
        }
        _ => true,
    };
    let faces = shown.mesh.faces.iter().zip(&shown.boxes);
    let looking_up = faces.filter(|(face, _)| looks_up(&face.surface));
    let lowest = looking_up.map(|(_, b)| b.min[2]).reduce(f64::min)?;
    Some((top - lowest).max(0.0))
}
