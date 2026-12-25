//! Whether a bolt gets as far as the part it is screwed into, from where its head comes to rest.
//!
//! A bolt that ends before that part begins holds nothing, whatever the order: it is no
//! hardware that could go in. Where the part begins is measured on the part, not read off the
//! mate frame, whose origin a design may put anywhere on the bolt's line (at the bottom of the
//! hole, say). The thread is the part's material within the bolt's own width, round its line at one
//! height ([`along`]): what stands there on one side alone, a lip over a recess, is none, nor a
//! stretch where it is cut away. A hole wider than that may hold a nut or an insert nobody modelled:
//! there the bolt only has to get into the hole, past its mouth and not still inside the part under
//! its head, and in one wider than its head nobody knows. A part that is on one side of the line alone
//! has no hole there at all: the bolt stands beside it.
//!
//! A bolt whose reach is not known is still hardware like any other: what is known to be wrong with
//! its hole or its tool is said, and only a found order stays undecided for it.

use super::{InsertionOrder, OrderOutcome, StuckHardware};
use crate::assembly::Transform;
use crate::bearing::{along, highest, lies, Footprint, Lies, Stretch};
use crate::geom::display::FaceSurface;
use crate::geom::{BBox, GeometryBackend, GeometryResult, Handle};
use crate::ir::{Connector, Design, StandardPartKind};
use crate::stacked_bolt::{
    hole_from, places, upper_and_lower, Level, Order, Place, Points, Shank, Unseen,
};

/// Less than this (mm) of a bolt in its part is none.
const LEAST_MM: f64 = 1e-4;

/// How thick and how long (mm) the piece of a bolt's line at its tip is whose surroundings are
/// measured.
const TIP_MM: f64 = 0.01;

/// How far a bolt gets into the part it is screwed into.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Reach {
    /// So much of it (mm) is in the thread, and so far it turns on its way there: from where its tip
    /// meets the thread (farther than it is in that, where the thread is interrupted).
    Engaged { deep: f64, turning: f64 },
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
    /// Not at all, as that part lies behind its head: its thread points away from it.
    Behind,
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
            Reach::Behind => {
                let [into, clamped] = members.map(called);
                return Some((
                    None,
                    format!(
                        "`{name}` points away from {into}, which it is screwed into: its head sits \
                         on {clamped}, and {into} lies behind that. The part with the thread comes \
                         first in `bolt`, and the `+Z` of the markers points to the head"
                    ),
                ));
            }
            Reach::Engaged { .. } | Reach::Unknown(_) => return None,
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

    /// Of a bolt that is screwed into the member `to` of its two.
    fn into(self, to: usize) -> Reach {
        match self {
            Reach::Short { length, needed, .. } => Reach::Short { length, needed, to },
            reach => reach,
        }
    }

    /// Whether it is long enough (`None`: nobody knows).
    fn kind(&self) -> Option<bool> {
        match self {
            Reach::Engaged { .. } => Some(true),
            Reach::Unknown(_) => None,
            _ => Some(false),
        }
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

/// The [`Reach`] of the bolt of `conn`, which has a place of its own: it stands on the line of the mate
/// frame `w` with its tip at `tip` ([`crate::assembly_export::fastener_pose`]), screwed into the placed
/// solid `into`, its head on `clamped`.
pub(super) fn located(
    design: &Design,
    conn: &Connector,
    w: &Transform,
    tip: [f64; 3],
    (into, clamped): (Handle, Handle),
    backend: &mut impl GeometryBackend,
) -> Reach {
    let Some(shank) = Shank::of(design, conn) else {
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

/// A bolt with its tip at `tip` in a part that has these stretches along its line. `None`: it is in none
/// that is round it.
fn engaged(stretches: &[Stretch], tip: f64) -> Option<Reach> {
    let over = || stretches.iter().filter(|s| s.round && s.high > tip);
    let deep: f64 = over().map(|s| s.high - s.low.max(tip)).sum();
    let turning = over().next()?.high - tip;
    (deep > LEAST_MM).then_some(Reach::Engaged { deep, turning })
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
    if backend.measure_bbox(into)?.min[2] > under_head - LEAST_MM {
        return Ok(Reach::Behind);
    }
    let up_to_the_head = [f64::NEG_INFINITY, under_head];
    let width = |outer: f64| Footprint {
        inner: bolt.core(),
        outer,
    };
    // (What stands in the way of its core is no thread, but is judged with its way in.)
    let thread = along(backend, into, width(bolt.thread()), up_to_the_head)?;
    if let Some(engaged) = engaged(&thread, tip) {
        return Ok(engaged);
    }
    // Farther in: a hole of the bolt's width, or only the floor of this one?
    let farther = hole_from(&thread, bolt, tip);
    let disc = |outer: f64| Footprint { inner: 0.0, outer };
    let facing = thread.iter().any(|s| s.facing && s.high > tip);
    if farther.is_none() && !facing {
        let beside = highest(backend, into, disc(bolt.thread()), under_head)?;
        if beside.is_some_and(|z| z - tip > LEAST_MM) {
            // (All of the part may be on that side.)
            if lies(backend, into, up_to_the_head)? == Some(Lies::Aside) {
                return Ok(Reach::Beside);
            }
            return Ok(Reach::Unknown(
                "the part it is screwed into has material for a thread on one side of it alone"
                    .into(),
            ));
        }
    }
    let clamped = crate::mechanism::place(backend, clamped, &w.inverse())?;
    let short = |backend: &mut _, begins: Option<f64>| -> GeometryResult<Reach> {
        // (Not for its length alone, when there is no hole for it under its head.)
        let solid = highest(backend, clamped, disc(bolt.core()), under_head)?;
        if solid.is_some_and(|z| z > tip) {
            return Ok(Reach::NoHole);
        }
        // (A frame on the face the part begins at is not off it by the kernel's noise.)
        let level = |z: f64| if z.abs() < 1e-6 { 0.0 } else { z };
        Ok(Reach::Short {
            length: bolt.length,
            needed: begins.map(|z| under_head - level(z)),
            to: 0,
        })
    };
    // Within the width of its head: what may hold a nut or an insert, and where the part begins under
    // the head for one that ends before.
    let wide = along(backend, into, width(bolt.head), up_to_the_head)?;
    let begins = wide.iter().find(|s| s.round && s.high <= tip + LEAST_MM);
    let begins = begins.map(|s| s.high);
    if lies(backend, into, [tip, under_head])? != Some(Lies::Round) {
        // It ends before the part, or never meets it.
        if lies(backend, into, [f64::NEG_INFINITY, tip])? != Some(Lies::Round) {
            return Ok(Reach::Beside);
        }
        return short(backend, begins);
    }
    // In a hole, or still inside a part that reaches into it? The nearer wall is the one.
    let beside = highest(backend, clamped, disc(bolt.head), tip + TIP_MM)?;
    if beside.is_some_and(|z| z > tip) {
        let end = backend.cylinder(TIP_MM, TIP_MM)?;
        let end = backend.translate(end, 0.0, 0.0, tip)?;
        if backend.separation(end, clamped)? < backend.separation(end, into)? {
            return short(backend, farther);
        }
    }
    Ok(match (engaged(&wide, tip), farther) {
        (Some(_), Some(z)) => Reach::Unknown(format!(
            "it ends in a hole wider than its thread, {} mm before the one of its width",
            crate::mounting::fmt(tip - z)
        )),
        (Some(engaged), None) => engaged,
        // (In a recess over its thread.)
        (None, Some(_)) => return short(backend, begins.or(farther)),
        (None, None) => Reach::Unknown(
            "the part it is screwed into has no material within the width of its head on every side, \
             and no nut or insert is modelled there"
                .into(),
        ),
    })
}

/// The [`Reach`] of bolts without a place of their own, by the solids they hold and what they are of:
/// for many bolts between two plates it is measured once.
#[derive(Default)]
pub(super) struct Stacked(Vec<(Alike, Reach)>);

/// Bolts that are alike: the two parts' solids, the screw and its washer.
type Alike = ([Option<Handle>; 2], [Option<(StandardPartKind, String)>; 2]);

impl Stacked {
    /// [`stacked`].
    pub(super) fn reach(
        &mut self,
        design: &Design,
        conn: &Connector,
        parts: [Option<Level>; 2],
        backend: &mut impl GeometryBackend,
    ) -> Reach {
        let solids = parts.map(|p| p.map(|p| p.solid));
        let bought = [conn.fastener(), conn.washer()].map(|i| {
            let part = design.standard_parts.get(i?)?;
            Some((part.kind, part.designation.clone()))
        });
        let alike = (solids, bought);
        if let Some((_, known)) = self.0.iter().find(|(a, _)| *a == alike) {
            return known.clone();
        }
        let reach = stacked(design, conn, parts, backend);
        self.0.push((alike, reach.clone()));
        reach
    }
}

/// The [`Reach`] of the bolt of `conn`, which has no place of its own, its head on the upper one of
/// its two `parts`. Where both have a hole for it, it is measured there. Where they have none, nobody
/// knows how thick the upper part is at its hole, and it is only known to be long enough, or too short,
/// when it is so wherever that is. Where not all of their holes were looked at, one of the others may be
/// its own: then both have to say the same.
fn stacked(
    design: &Design,
    conn: &Connector,
    parts: [Option<Level>; 2],
    backend: &mut impl GeometryBackend,
) -> Reach {
    let Some(bolt) = Shank::of(design, conn) else {
        return Reach::Unknown("it is no screw".into());
    };
    let [Some(a), Some(b)] = parts else {
        return Reach::Unknown("the parts it holds could not be measured".into());
    };
    let parts = [a, b];
    let order = match upper_and_lower(backend, parts) {
        Ok(order) => order,
        Err(e) => {
            return Reach::Unknown(format!(
                "which of the two parts lies over the other could not be measured: {}",
                e.message
            ))
        }
    };
    let (upper, lower) = (parts[order[0]], parts[order[1]]);
    let mark = backend.arena_mark();
    let found = in_their_holes(design, conn, bolt, (parts, order), backend);
    let mut failed = None;
    let found = found.unwrap_or_else(|e| {
        failed = Some(format!("their holes could not be measured ({})", e.message));
        // (Of a block or a cylinder the design says all, and where no bore of theirs lets the head through
        // nothing depends on where the bolt is.)
        let narrow = |p: Level| p.bore.is_some_and(|d| d < bolt.bears);
        InHoles {
            unseen: (!narrow(upper) || !narrow(lower)).then_some("none could be measured"),
            ..Default::default()
        }
    });
    // (One that was not looked at may be the one it is in.)
    let why = failed.unwrap_or_else(|| {
        format!(
            "not every hole of the two parts was looked at ({}), and it may not be long enough at \
             another one",
            found.unseen.unwrap_or_default()
        )
    });
    let complete = found.unseen.is_none();
    let known = match found.reach {
        Some(reach) if complete || reach.kind().is_none() => reach,
        reach => {
            let anywhere = wherever_it_is(bolt, (upper, lower), backend);
            let anywhere = anywhere.into(order[1]);
            match (reach, anywhere.kind()) {
                (None, _) if complete => anywhere,
                (reach, Some(false)) => reach
                    .filter(|r| r.kind() == Some(false))
                    .unwrap_or(anywhere),
                // (Any hole is one it may be in until one for its thread is found, also one that is wider
                // than its head.)
                (Some(reach), Some(true)) if found.threaded && reach.kind() == Some(true) => reach,
                _ => not_known(&why),
            }
        }
    };
    let _ = backend.arena_truncate(mark);
    known
}

/// That the place of a bolt decides, and is not known.
fn not_known(why: &str) -> Reach {
    Reach::Unknown(format!(
        "{why}, and where its hole is is not known: give both its interfaces a locator"
    ))
}

/// What the holes that both parts have for a bolt say of it.
#[derive(Default)]
struct InHoles {
    /// `None`: they have none.
    reach: Option<Reach>,
    /// [`crate::stacked_bolt::Places::unseen`] and [`crate::stacked_bolt::Places::threaded`].
    unseen: Option<Unseen>,
    threaded: bool,
}

/// The [`Reach`] of a bolt at the holes that both `parts`, which as a whole have this [`Order`], have for it.
fn in_their_holes(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    parts: ([Level; 2], Order),
    backend: &mut impl GeometryBackend,
) -> GeometryResult<InHoles> {
    let places = places(design, conn, bolt, parts, backend)?;
    let mut found: Vec<(&Place, Reach)> = Vec::new();
    for place in &places.all {
        let w = Transform::translation(place.at[0], place.at[1], 0.0);
        let tip = place.seat + bolt.washer - bolt.length;
        let [upper, lower] = place.parts;
        let reach = match engaged(&place.thread, tip) {
            Some(reach) => reach,
            None => measured(bolt, &w, tip, [lower, upper], backend)?,
        };
        found.push((place, reach.into(place.order[1])));
    }
    // (The bolt has play: right beside a place where it holds it is still in that hole. Of a kind it may hold at
    // one end and not at the other: then nobody knows where between them it does.)
    let holds = |reach: &Reach| reach.kind() == Some(true);
    let nowhere = found.iter().filter(|(_, r)| !holds(r));
    let nowhere: Vec<usize> = nowhere.map(|(place, _)| place.kind).collect();
    let all_of = |kind: usize| places.kinds.get(kind).into_iter().flatten().copied();
    let mut held = Points::new(0.5 * bolt.nominal);
    let mut known: Vec<usize> = Vec::new();
    for (place, _) in found.iter().filter(|(_, r)| holds(r)) {
        held.put(place.at);
        if !nowhere.contains(&place.kind) && !known.contains(&place.kind) {
            known.push(place.kind);
            all_of(place.kind).for_each(|at| held.put(at));
        }
    }
    found.retain(|(place, r)| holds(r) || !all_of(place.kind).all(|at| held.has(at)));
    let all: Vec<Reach> = found.into_iter().map(|(_, r)| r).collect();
    let undecided = all.iter().find(|r| matches!(r, Reach::Unknown(_)));
    let differ = all.iter().any(|r| r.kind() != all[0].kind());
    let reach = match undecided {
        Some(_) if differ => Some(not_known(
            "it is not shown to be long enough at every hole both parts have for it",
        )),
        Some(why) => Some(why.clone()),
        None if differ => Some(not_known(
            "it is long enough at one of the holes both parts have, and not at another",
        )),
        // (Of several alike: the one it goes into the least, or that it misses by the least.)
        None => {
            let by = |r: &Reach| match r {
                Reach::Engaged { deep, .. } => *deep,
                Reach::Short { needed, .. } => needed.unwrap_or(f64::INFINITY),
                _ => 0.0,
            };
            all.into_iter().min_by(|a, b| by(a).total_cmp(&by(b)))
        }
    };
    Ok(InHoles {
        reach,
        unseen: places.unseen,
        threaded: places.threaded(),
    })
}

/// The [`Reach`] of a bolt that may be anywhere on the two parts: it has to get out of the upper one,
/// and to the other, as low as that may begin.
fn wherever_it_is(
    bolt: Shank,
    (upper, lower): (Level, Level),
    backend: &mut impl GeometryBackend,
) -> Reach {
    let (length, washer) = (bolt.length, bolt.washer);
    let to = |begins: f64| upper.top - upper.bottom.min(begins) + washer;
    let farthest = lowest_beginning(backend, bolt, (upper, lower)).map(to);
    if let Some(whole) = farthest.filter(|whole| length - whole > LEAST_MM) {
        return Reach::Engaged {
            deep: length - whole,
            turning: length - whole,
        };
    }
    let faces = faces_up(backend, upper.solid).unwrap_or_default();
    let Some(lowest) = faces.iter().map(|b| b.min[2]).reduce(f64::min) else {
        return Reach::Unknown("the part under its head could not be measured".into());
    };
    // (Its head sits no lower than the lowest face that carries one, and the other part begins no
    // higher than its top.)
    if lowest.min(upper.top) + washer - lower.top - length >= -LEAST_MM {
        return Reach::Short {
            length,
            needed: Some(to(lower.top)),
            to: 0,
        };
    }
    let whole = farthest.unwrap_or_else(|| to(lower.top));
    let [length, whole] = [length, whole].map(crate::mounting::fmt);
    not_known(&format!(
        "it is {length} mm long, its head may sit up to {whole} mm from where the other part begins"
    ))
}

/// So many faces of a part are held against each other at most.
const MAX_FACES: usize = 4000;

/// How low (mm) the lower part may begin where a bolt is that goes through the upper one: at the bottom
/// of the deepest recess it has there. (What is no wider than the thread is the floor of a hole.)
fn lowest_beginning(
    backend: &mut impl GeometryBackend,
    bolt: Shank,
    (upper, lower): (Level, Level),
) -> Option<f64> {
    let Some(faces) = faces_up(backend, lower.solid) else {
        return lower.bore.map(|_| lower.top);
    };
    let there = backend.measure_bbox(upper.solid).ok()?;
    if faces.len() > MAX_FACES {
        return None;
    }
    // Those that touch are one floor.
    let mut floors: Vec<BBox> = Vec::new();
    for mut face in faces {
        for k in 0..2 {
            face.min[k] = face.min[k].max(there.min[k]);
            face.max[k] = face.max[k].min(there.max[k]);
        }
        if (0..2).any(|k| face.min[k] > face.max[k]) {
            continue;
        }
        let touches = |b: &BBox| {
            (0..3).all(|k| b.min[k] - 1e-6 <= face.max[k] && face.min[k] - 1e-6 <= b.max[k])
        };
        let (mut own, others): (Vec<BBox>, Vec<BBox>) = floors.iter().partition(|b| touches(b));
        own.push(face);
        floors = others;
        floors.push(super::box_union(&own, &Vec::from_iter(0..own.len())));
    }
    let wide = |b: &BBox| (0..2).all(|k| b.max[k] - b.min[k] > bolt.thread());
    floors.retain(wide);
    floors.sort_by(|a, b| a.min[2].total_cmp(&b.min[2]));
    let lowest = floors.iter().find(|floor| !covered(backend, lower, floor));
    Some(lowest.map_or(lower.top, |b| b.min[2].min(lower.top)))
}

/// Whether there is nothing but material of the part over this floor of it (a bore across it): no bolt
/// gets there from above.
fn covered(backend: &mut impl GeometryBackend, part: Level, floor: &BBox) -> bool {
    let size: [f64; 3] = [
        floor.max[0] - floor.min[0],
        floor.max[1] - floor.min[1],
        part.top - floor.max[2],
    ];
    let mut filled = || -> GeometryResult<f64> {
        let over = backend.box3(size[0], size[1], size[2])?;
        let over = backend.translate(over, floor.min[0], floor.min[1], floor.max[2])?;
        let filled = backend.intersect(part.solid, over)?;
        backend.volume(filled)
    };
    let all = size[0] * size[1] * size[2];
    // (Of a mesh there is no volume.)
    size[2] > LEAST_MM && filled().is_ok_and(|v| (all - v).abs() < 1e-6 * all)
}

/// The boxes of the faces of a part that look up: a head may sit there, or the part begin.
fn faces_up(backend: &mut impl GeometryBackend, solid: Handle) -> Option<Vec<BBox>> {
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
    Some(looking_up.map(|(_, b)| *b).collect())
}
