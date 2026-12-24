//! A link of a ride's chain, and what it CARRIES: put together on the bench before the chain is
//! ([`crate::ride_assembly`] proves the rest), part by part like every group that is ([`Workbench`]).
//!
//! What the bench does not show is asked of the search itself, with nothing but the link there: a
//! part with a motion of its own (a snap, a keyed turn), one drawn without clearance, and in the
//! end one that only goes in along a path with turns. The collar of a chain's joint is left on its
//! link: how it gets there is part of the chain's own proof.
//!
//! A part goes on straight along its mates or where what is round it leads it: the faces of the link,
//! of the other parts on that, and its own ([`Leads`]). A thin sheet may pass a thin wall between two of
//! the search's samples, so the way of a plain part is looked at between them too ([`hits_between`]).

use super::advanced::RigidAssembly;
use super::bench::{Piece, Workbench};
use super::dismantle::{called, cannot_leave};
use super::{aboard, fastener_path::dot, Judge, LocatedGeom, RigidPath, StuckHardware};
use crate::assembly::SolveResult;
use crate::discharge::Status;
use crate::geom::display::FaceSurface;
use crate::geom::{BBox, GeometryBackend, Handle};

/// Of how many directions round a part, those of the largest faces first, the ways are tried.
const MAX_SIDES: usize = 12;

/// So many ways, along the first ones and back, a path with turns is searched along as well.
pub(super) const MAJOR_WAYS: usize = 6;

/// How near (mm) to a part a face has to be to lead it.
const NEAR_MM: f64 = 2.0;

/// The faces of the bodies on a link, for the ways they lead a part in or out.
///
/// A link stands in its track at any angle, so a pocket in it, or in a tray on it, is along no axis of
/// the world, and the mate of what is in there need not say where it is open. A flat face leads along
/// its normal, a round one along its axis; and what slides between two flat faces goes along both of
/// them, square to the two normals: a slot that is open at its ends has no face that looks that way.
pub(super) struct Leads {
    /// By body: which way each face leads, whether it is flat, its area and its box.
    faces: Vec<(usize, [f64; 3], bool, f64, BBox)>,
}

/// The ways of [`Leads::ways`].
pub(super) struct Ways {
    /// Along a normal or an axis.
    pub faces: Vec<[f64; 3]>,
    /// Along two faces.
    pub between: Vec<[f64; 3]>,
}

impl Leads {
    /// `bodies`: the solids of what is on the link, and of that itself, each with its number.
    pub(super) fn read(backend: &mut impl GeometryBackend, bodies: &[(usize, Handle)]) -> Leads {
        let handles: Vec<Handle> = bodies.iter().map(|b| b.1).collect();
        let shown = backend.display_meshes(&handles, &|_| 0.1);
        let mut faces = Vec::new();
        for (&(body, _), shown) in bodies.iter().zip(shown) {
            let Ok(shown) = shown else { continue };
            for (face, bounds) in shown.mesh.faces.iter().zip(&shown.boxes) {
                let (d, flat) = match &face.surface {
                    FaceSurface::Plane { normal, .. } => (normal, true),
                    FaceSurface::Cylinder { axis, .. } | FaceSurface::Cone { axis, .. } => {
                        (axis, false)
                    }
                    _ => continue,
                };
                faces.push((body, shown.at.apply_dir(*d), flat, face.area, *bounds));
            }
        }
        Leads { faces }
    }

    /// Where the faces near the body `m`, which stands in the box `at`, and its own lead it.
    pub(super) fn ways(&self, m: usize, at: &BBox) -> Ways {
        let near = |b: &BBox| {
            (0..3).all(|k| at.min[k] - NEAR_MM <= b.max[k] && b.min[k] - NEAR_MM <= at.max[k])
        };
        let mut sides: Vec<([f64; 3], bool, f64)> = Vec::new();
        for &(body, d, flat, area, ref bounds) in &self.faces {
            if body != m && !near(bounds) {
                continue;
            }
            let same = |s: &&mut ([f64; 3], bool, f64)| dot(s.0, d).abs() > 1.0 - 1e-9;
            match sides.iter_mut().find(same) {
                Some((_, any_flat, sum)) => {
                    *any_flat |= flat;
                    *sum += area;
                }
                None => sides.push((d, flat, area)),
            }
        }
        sides.sort_by(|a, b| b.2.total_cmp(&a.2));
        sides.truncate(MAX_SIDES);
        let walls: Vec<([f64; 3], f64)> =
            (sides.iter().filter(|s| s.1)).map(|s| (s.0, s.2)).collect();
        // (The larger the smaller one of the two faces is, the sooner.)
        let mut between: Vec<([f64; 3], f64)> = Vec::new();
        for (i, &(a, of_a)) in walls.iter().enumerate() {
            for &(b, of_b) in &walls[i + 1..] {
                let c = [
                    a[1] * b[2] - a[2] * b[1],
                    a[2] * b[0] - a[0] * b[2],
                    a[0] * b[1] - a[1] * b[0],
                ];
                let long = dot(c, c).sqrt();
                let c = c.map(|x| x / long);
                let known = |d: [f64; 3]| dot(d, c).abs() > 1.0 - 1e-9;
                let led = sides.iter().any(|s| known(s.0)) || between.iter().any(|d| known(d.0));
                if long > 1e-3 && !led {
                    between.push((c, of_a.min(of_b)));
                }
            }
        }
        between.sort_by(|a, b| b.1.total_cmp(&a.1));
        let both = |d: [f64; 3]| [d, d.map(|x| -x)];
        Ways {
            faces: sides.iter().flat_map(|s| both(s.0)).collect(),
            between: between.iter().flat_map(|d| both(d.0)).collect(),
        }
    }
}

/// How a link and what it carries go together.
#[derive(Default)]
pub(super) struct OnTheLink {
    /// What comes off the link, in that order.
    pub off: Vec<Piece>,
    /// The members and the hardware that do not, or that the chain's own proof is about.
    left: Vec<usize>,
    /// The parts that go on along a path with turns.
    pub paths: Vec<(usize, RigidPath)>,
    /// The hardware that cannot go in, and why.
    pub stuck: Vec<(Status, StuckHardware)>,
    /// What cannot be put onto the link, in words.
    pub shut_in: Vec<(Status, String)>,
    /// The bought parts that go onto it by themselves ([`super::aboard`]).
    pub steps: Vec<usize>,
}

/// Take what is on the link `base` off it. `unit`: the link, what it carries and the hardware
/// between them; `collars`: of the chain's joints.
pub(super) fn take_apart(
    geom: &mut LocatedGeom<'_>,
    solved: &SolveResult,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    link: (usize, &[usize], &[usize]),
) -> OnTheLink {
    let mut steps = Vec::new();
    loop {
        let mut found = off_the_link(geom, solved, judge, backend, link);
        // (As on the machine: a bought part that is in the way there may go on later.)
        let mut there = vec![false; geom.handles.len()];
        for &x in found.left.iter().chain([&link.0]) {
            there[x] = true;
        }
        let more = match found.stuck.is_empty() && found.shut_in.is_empty() {
            true => Vec::new(),
            false => {
                let on_it = (link.0, &there[..]);
                let some = aboard::set_apart_where_it_helps(geom, judge, backend, on_it, &mut []);
                match some.is_empty() {
                    true => aboard::set_all_apart(geom, judge, &there, &mut []),
                    false => some,
                }
            }
        };
        if more.is_empty() {
            found.steps = steps;
            return found;
        }
        steps.extend(more);
    }
}

/// [`take_apart`] with what is bought where it is.
fn off_the_link(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    (base, unit, collars): (usize, &[usize], &[usize]),
) -> OnTheLink {
    let mut out = OnTheLink::default();
    let mut bench = Workbench::new(geom, base, unit, Vec::new());
    let carried = |bench: &Workbench<'_, '_>| -> Vec<usize> {
        let mut left = bench.left();
        left.retain(|m| !collars.contains(m));
        left
    };
    let mut unsure = false;
    while !bench.take_apart(backend) {
        let left = carried(&bench);
        let hardware = geom.hardware().any(|h| bench.present[h]);
        if left.is_empty() && !hardware {
            break;
        }
        if let Some(pieces) = next_judged(geom, judge, backend, &left, &bench.present, &mut unsure)
        {
            pieces.into_iter().for_each(|p| bench.take(p));
            continue;
        }
        let round = RigidAssembly {
            geom,
            solved,
            base,
            present: &bench.present,
            moved: &vec![false; geom.graph.parts.len()],
        }
        .withdraw(judge, backend);
        match round {
            Ok(found) if !collars.contains(&found.base) => {
                for (h, way) in found.first {
                    bench.take(Piece::Hardware(h, way));
                }
                // (Of a group the ways onto each other are not those onto the link.)
                if found.bench.is_empty() {
                    out.paths.extend(found.path.map(|path| (found.base, path)));
                }
                for piece in found.bench {
                    bench.take(match piece {
                        Piece::Member(m, _) => Piece::Member(m, None),
                        nut => nut,
                    });
                }
                bench.take(Piece::Member(found.base, None));
            }
            _ => break,
        }
    }
    // Hardware that cannot go in says why the parts it holds do not come off.
    let there = bench.present.clone();
    for h in geom.hardware().filter(|&h| there[h]) {
        let stuck = cannot_leave(geom, judge, backend, h, &there);
        out.stuck
            .extend(stuck.filter(|(st, _)| *st != Status::Pass));
    }
    if out.stuck.is_empty() {
        let names = crate::assembly::member_display_names(geom.design, geom.graph);
        let named = |o: usize| called(geom, &names, o).1;
        for m in carried(&bench) {
            let what = match judge.in_the_way_of(geom, backend, m, &there) {
                _ if unsure => "what is in its way could not all be measured".to_string(),
                Some(o) if o != base => format!("{} is in its way", named(o)),
                _ => "no way was found past that, straight on or with turns".to_string(),
            };
            let (status, cannot) = match unsure {
                true => (Status::Indeterminate, "is not shown to go"),
                false => (Status::Fail, "cannot be put"),
            };
            let why = format!(
                "{} {cannot} onto its link {}: {what}",
                named(m),
                named(base)
            );
            out.shut_in.push((status, why));
        }
    }
    out.left = (0..there.len())
        .filter(|&x| there[x] && x != base)
        .collect();
    out.off = bench.off;
    out
}

/// The first of the parts `left` on the link that the search lets out of the state `present`, its
/// hardware first.
fn next_judged(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    left: &[usize],
    present: &[bool],
    unsure: &mut bool,
) -> Option<Vec<Piece>> {
    *unsure = false;
    for &m in left {
        let leave = judge.leave(geom, backend, m, present);
        *unsure |= leave.status == Status::Indeterminate;
        if leave.status != Status::Pass {
            continue;
        }
        let mut there = present.to_vec();
        let mut pieces = Vec::new();
        for h in leave.first {
            pieces.push(Piece::Hardware(
                h,
                judge.first_clear(geom, backend, h, &there)?,
            ));
            there[h] = false;
        }
        let way = (0..geom.cands[m].len()).find(|&k| {
            judge.along(geom, backend, (m, k), &there) == Status::Pass
                && !hits_between(geom, backend, (m, k), &there)
        });
        if let Some(way) = way {
            pieces.push(Piece::Member(m, Some(way)));
            return Some(pieces);
        }
    }
    None
}

/// Whether the way `k` of the plain part `m` out of the state `present`, clear at every sample, runs
/// into something between two of them. (What is not found is no proof: a tight fit cannot be shown to
/// be clear all the way.)
fn hits_between(
    geom: &LocatedGeom<'_>,
    backend: &mut impl GeometryBackend,
    (m, k): (usize, usize),
    present: &[bool],
) -> bool {
    if !super::advanced::plain(geom, m) {
        return false;
    }
    let way = geom.cands[m][k];
    let there = geom.without(m, present);
    let others: Vec<usize> = (0..there.len()).filter(|&o| there[o]).collect();
    let moving = std::iter::once(m).chain(geom.along(m, present));
    let mark = backend.arena_mark();
    let mut hits = false;
    'bodies: for x in moving {
        let (mut body, Some(mut bounds)) = (geom.handles[x], geom.sboxes[x]) else {
            continue;
        };
        for (axis, travel) in way.pre.into_iter().chain([(way.axis, way.retraction)]) {
            for &o in others.iter().filter(|&&o| !geom.unjudged(x, o)) {
                let Some(its) = geom.sboxes[o] else { continue };
                let excused = geom.coax.contains(x, o);
                let past = super::continuous_slide_status(
                    backend,
                    body,
                    &bounds,
                    geom.handles[o],
                    &its,
                    axis,
                    travel,
                    super::PRESS_FIT_ALLOWANCE,
                    excused,
                );
                // (An engaged thread is no collision.)
                let engaged = geom.threaded(o, x).is_some()
                    || geom.hole_cut(o, x, axis).is_some()
                    || geom.hole_cut(x, o, axis.map(|d| -d)).is_some();
                if past == Status::Fail && !engaged {
                    hits = true;
                    break 'bodies;
                }
            }
            let Ok(corner) = super::translate_sample(backend, body, axis, travel) else {
                break;
            };
            (body, bounds) = (corner, super::shifted_box(&bounds, axis, travel));
        }
    }
    let _ = backend.arena_truncate(mark);
    hits
}
