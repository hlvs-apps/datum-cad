//! A link of a ride's chain, and what it CARRIES: put together on the bench before the chain is
//! ([`crate::ride_assembly`] proves the rest), part by part like every group that is ([`Workbench`]).
//!
//! What the bench does not show is asked of the search itself, with nothing but the link there: a
//! part with a motion of its own (a snap, a keyed turn), one drawn without clearance, and in the
//! end one that only goes in along a path with turns. The collar of a chain's joint is left on its
//! link: how it gets there is part of the chain's own proof.
//!
//! A part goes on straight along its mates or where the faces of the link lead it ([`leads`]).

use super::advanced::RigidAssembly;
use super::bench::{Piece, Workbench};
use super::dismantle::{called, cannot_leave};
use super::{aboard, fastener_path::dot, Judge, LocatedGeom, RigidPath, StuckHardware};
use crate::assembly::SolveResult;
use crate::discharge::Status;
use crate::geom::display::FaceSurface;
use crate::geom::{GeometryBackend, Handle};

/// How many ways the faces of a link lead are tried, those of its largest faces first.
const MAX_LEADS: usize = 48;

/// Where the faces of the solid `link` lead a part in or out: along the normal of a flat one, and
/// along the axis of a round one, either way. A link stands in its track at any angle, so a pocket
/// in it is along no axis of the world, and the mate of what is in there need not say where it is
/// open.
pub(super) fn leads(backend: &mut impl GeometryBackend, link: Handle) -> Vec<[f64; 3]> {
    let shown = backend.display_meshes(&[link], &|_| 0.1).pop();
    let Some(Ok(shown)) = shown else {
        return Vec::new();
    };
    let mut found: Vec<([f64; 3], f64)> = Vec::new();
    for face in &shown.mesh.faces {
        let (FaceSurface::Plane { normal: d, .. } | FaceSurface::Cylinder { axis: d, .. }) =
            &face.surface
        else {
            continue;
        };
        let d = shown.at.apply_dir(*d);
        match (found.iter_mut()).find(|(e, _)| dot(*e, d).abs() > 1.0 - 1e-9) {
            Some((_, area)) => *area += face.area,
            None => found.push((d, face.area)),
        }
    }
    found.sort_by(|a, b| b.1.total_cmp(&a.1));
    let found = found.into_iter().take(MAX_LEADS / 2);
    found.flat_map(|(d, _)| [d, d.map(|x| -x)]).collect()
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
        let way = judge.first_clear(geom, backend, m, &there)?;
        pieces.push(Piece::Member(m, Some(way)));
        return Some(pieces);
    }
    None
}
