//! Continuous clearance for a direct living hinge between two rigid sides.

use super::Hinge;
use crate::assembly::{AssemblyGraph, SolveResult};
use crate::assembly_collision::{spring_hardware, SPRING_OVERLAP_EPS};
use crate::diag::Diagnostic;
use crate::geom::{lower_shape_to, GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::ir::{Design, MechKind};
use crate::mechanism::place;
use crate::spring::{SpringBindings, SpringSite, SpringSiteId};
use crate::spring_pose::general::Body;

const MAX_PROBES: usize = 256;
const GAP_EPS: f64 = 1e-6;

pub(crate) struct CertifiedSweep {
    pub site: SpringSiteId,
    pub effort: [f64; 2],
    pub strain: [f64; 2],
    pub probes: usize,
    pub pairs: Vec<(usize, usize)>,
}

/// Proves the complete interval by bounding displacements from its midpoint.
/// Use only after the two sides and their finished ownership are established.
pub(crate) fn certify(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    members: &[Option<Handle>],
    id: SpringSiteId,
    [lo, hi]: [f64; 2],
    backend: &mut impl GeometryBackend,
) -> Result<CertifiedSweep, Diagnostic> {
    let Some(site) = design.spring_sites.get(id.0) else {
        return Err(
            Diagnostic::error("missing living-hinge site", crate::span::Span::new(0, 0))
                .with_code("E0831"),
        );
    };
    let fail = |why: String, code| site.diagnostic(design, why, code);
    let bounds = |why: &str| fail(why.to_owned(), "W0830");
    let measure = |e: GeometryError| fail(e.message, "W0831");
    let bindings = SpringBindings::new(design, graph);
    let group = bindings
        .resolve(site)?
        .ok_or_else(|| bounds("living hinge is outside this motion scope"))?;
    let crate::spring::SpringMount::Flexure { joint } = site.mount else {
        return Err(bounds("living-hinge coordinate is unavailable"));
    };
    if graph
        .edges
        .iter()
        .filter(|e| {
            design
                .connectors
                .get(e.connector)
                .and_then(|c| c.kind.mech_joint())
                .is_some()
        })
        .count()
        != 1
        || design
            .spring_sites
            .iter()
            .enumerate()
            .any(|(i, other)| i != id.0 && !matches!(bindings.resolve(other), Ok(None)))
        || design
            .spring_stops
            .iter()
            .any(|s| !matches!(bindings.owner(s.hit), crate::spring::Owner::Missing))
    {
        return Err(bounds(
            "coupled living-hinge motion has no certified travel bound",
        ));
    }
    let rigid = crate::retention::bilateral_clusters(design, graph);
    let (Some(&a), Some(&b)) = (rigid.get(group.a), rigid.get(group.b)) else {
        return Err(bounds("living-hinge rigid sides are unavailable"));
    };
    if a == b
        || rigid.iter().any(|&r| r != a && r != b)
        || graph.edges.iter().any(|e| {
            let Some(c) = design.connectors.get(e.connector) else {
                return true;
            };
            c.kind.mech_joint() != Some(joint)
                && (rigid.get(e.a) != rigid.get(e.b)
                    || c.removed_dof() != crate::ir::DofSet::ALL
                    || c.intended_free != crate::ir::DofSet::EMPTY)
        })
    {
        return Err(bounds(
            "living hinge does not separate two bilateral rigid sides",
        ));
    }
    let p = crate::spring_pose::general::resolve(design, solved, &bindings, id, site, group)?
        .ok_or_else(|| bounds("living-hinge build pose is unmeasured"))?;
    let Body::Flexure { hinge, up, load } = p.body else {
        return Err(bounds("living-hinge web is unavailable"));
    };
    let Some(load) = load else {
        return Err(fail(
            "living-hinge reactions lack a bounded planar load path".into(),
            "W0833",
        ));
    };
    let check = |q| {
        hinge
            .limits(q, up, load, load)
            .map(|p| p.0)
            .map_err(|(code, why)| fail(why, code))
    };
    let end_strain = [check(lo)?, check(hi)?];
    let min_angle = if lo <= 0.0 && hi >= 0.0 {
        0.0
    } else {
        lo.abs().min(hi.abs())
    };

    let mark = backend.arena_mark();
    let result = (|| {
        let local = p.frames.map(|f| f.inverse());
        let mut sides = [Vec::new(), Vec::new()];
        let mut obstacles = [Vec::new(), Vec::new()];
        let mut halves = [None, None];
        for (i, &cluster) in rigid.iter().enumerate() {
            let side = usize::from(cluster == b);
            let world = members
                .get(i)
                .copied()
                .flatten()
                .ok_or_else(|| bounds("a finished hinge obstacle is missing"))?;
            let body = place(backend, world, &local[side]).map_err(measure)?;
            sides[side].push(body);
            if [group.a, group.b][side] == i {
                halves[side] = Some(body);
            } else {
                obstacles[side].push(body);
            }
        }
        for h in spring_hardware(design, graph, solved, members, backend) {
            let cluster = h
                .owner
                .and_then(|m| rigid.get(m))
                .ok_or_else(|| bounds("hinge hardware has no rigid owner"))?;
            let side = usize::from(*cluster == b);
            let body = h.handle.map_err(|why| fail(why, "W0831"))?;
            let body = place(backend, body, &local[side]).map_err(measure)?;
            sides[side].push(body);
            obstacles[side].push(body);
        }
        let [Some(a), Some(b)] = halves else {
            return Err(bounds("the finished hinge halves are missing"));
        };
        let [abox, bbox] = [a, b].map(|h| backend.measure_bbox_tight(h));
        if abox.map_err(measure)?.max[0] > GAP_EPS || bbox.map_err(measure)?.min[0] < -GAP_EPS {
            // In its own terminal frame the web stays on the free side of the
            // root plane: x = (R + y) sin(phi) (or the reversed counterpart),
            // with positive radius. This proves clearance all the way to the
            // touching root, where a distance-only certificate cannot close.
            return Err(bounds(
                "the hinge halves must stay behind their root planes to bound root clearance",
            ));
        }
        // Root attachment is invariant in each half's frame. Check both the
        // operating geometry. Insertion checks the relaxed print independently.
        let web = p.lower_world(design, backend)?;
        p.bearing(design, web, members, backend)?;
        let [a, b] = [combine(backend, &sides[0]), combine(backend, &sides[1])];
        let (Some(a), Some(b)) = (a.map_err(measure)?, b.map_err(measure)?) else {
            return Err(bounds("the hinge sweep needs both complete rigid sides"));
        };
        let mut obstacle = [None; 2];
        for (out, bodies) in obstacle.iter_mut().zip(obstacles) {
            *out = combine(backend, &bodies).map_err(measure)?;
        }
        let bbox = backend.measure_bbox_tight(b).map_err(measure)?;
        let reach = bbox.min[0]
            .abs()
            .max(bbox.max[0].abs())
            .hypot(bbox.min[1].abs().max(bbox.max[1].abs()));
        let mut work = vec![(lo, hi)];
        let mut probes = 0;
        for q in [lo, hi] {
            let mark = backend.arena_mark();
            let witness = clearance(backend, site, hinge, [a, b], obstacle, q);
            backend.arena_truncate(mark).map_err(measure)?;
            if witness
                .map_err(measure)?
                .into_iter()
                .any(|gap| gap == f64::NEG_INFINITY)
            {
                return Err(fail(
                    format!(
                        "living-hinge motion overlaps finished geometry at {:.6}°",
                        q.to_degrees()
                    ),
                    "E0839",
                ));
            }
            probes += 1;
        }
        while let Some((lo, hi)) = work.pop() {
            let mid = lo + (hi - lo) / 2.0;
            if probes >= MAX_PROBES {
                return Err(bounds(
                    "living-hinge clearance exhausted its interval subdivision budget",
                ));
            }
            probes += 1;
            let mark = backend.arena_mark();
            let witness = clearance(backend, site, hinge, [a, b], obstacle, mid);
            backend.arena_truncate(mark).map_err(measure)?;
            let gaps = witness.map_err(measure)?;
            let half = (hi - lo) / 2.0;
            let rates = [
                hinge.length / 2.0 + reach,
                hinge.travel_rate(),
                hinge.travel_rate(),
            ];
            if gaps
                .into_iter()
                .zip(rates)
                .all(|(gap, rate)| gap > rate * half + GAP_EPS)
            {
                continue;
            }
            if gaps.contains(&f64::NEG_INFINITY) {
                return Err(fail(
                    format!(
                        "living-hinge motion overlaps finished geometry at {:.6}°",
                        mid.to_degrees()
                    ),
                    "E0839",
                ));
            }
            if half <= 1e-7 {
                return Err(bounds(
                    "living-hinge contact could not be separated between samples",
                ));
            }
            work.extend([(mid, hi), (lo, mid)]);
        }
        let pairs = rigid
            .iter()
            .enumerate()
            .flat_map(|(i, a)| {
                rigid
                    .iter()
                    .enumerate()
                    .skip(i + 1)
                    .filter_map(move |(j, b)| (a != b).then_some((i, j)))
            })
            .collect();
        Ok(CertifiedSweep {
            site: id,
            effort: [hinge.rate() * lo, hinge.rate() * hi],
            strain: [check(min_angle)?, end_strain[0].max(end_strain[1])],
            probes,
            pairs,
        })
    })();
    backend.arena_truncate(mark).map_err(measure)?;
    result
}

fn combine(backend: &mut impl GeometryBackend, parts: &[Handle]) -> GeometryResult<Option<Handle>> {
    match parts {
        [] => Ok(None),
        [h] => Ok(Some(*h)),
        _ => backend.compound(parts).map(Some),
    }
}

fn clearance(
    backend: &mut impl GeometryBackend,
    site: &SpringSite,
    hinge: Hinge,
    [a, b]: [Handle; 2],
    [oa, ob]: [Option<Handle>; 2],
    q: f64,
) -> GeometryResult<[f64; 3]> {
    let motion = hinge.motion(q);
    let moved = place(backend, b, &motion)?;
    let members = separation(backend, a, moved)?;
    if oa.is_none() && ob.is_none() {
        return Ok([members, f64::INFINITY, f64::INFINITY]);
    }
    let mut scratch = Design::default();
    let id = hinge.geometry(&mut scratch, q, site.span);
    let (web, _) = lower_shape_to(&scratch, backend, id).map_err(|_| {
        GeometryError::new("could not measure the web during its living-hinge sweep")
    })?;
    let gap_a = if let Some(oa) = oa {
        separation(backend, oa, web)?
    } else {
        f64::INFINITY
    };
    let gap_b = if let Some(ob) = ob {
        let relative = place(backend, web, &motion.inverse())?;
        separation(backend, ob, relative)?
    } else {
        f64::INFINITY
    };
    // A sub-tolerance near-straight B-rep represents the limiting box.
    let approx = if q.abs() < 1e-8 {
        hinge.travel_rate() * q.abs()
    } else {
        0.0
    };
    Ok([members, gap_a - approx, gap_b - approx])
}

fn separation(backend: &mut impl GeometryBackend, a: Handle, b: Handle) -> GeometryResult<f64> {
    let d = backend.separation(a, b)?;
    if d <= GAP_EPS && backend.common_volume(a, b)? > SPRING_OVERLAP_EPS {
        return Ok(f64::NEG_INFINITY);
    }
    if !d.is_finite() || d < 0.0 {
        return Err(GeometryError::new(
            "invalid distance between finished living-hinge bodies",
        ));
    }
    Ok(d)
}

pub(crate) fn site_for_joint(design: &Design, joint: usize) -> Option<SpringSiteId> {
    let MechKind::Flexure { site } = design.mech_joints.get(joint)?.kind else {
        return None;
    };
    Some(site)
}
