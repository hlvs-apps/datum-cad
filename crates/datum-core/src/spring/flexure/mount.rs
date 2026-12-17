//! Treat a fused living hinge as one incoming print during assembly.

use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult, SubPart, Transform};
use crate::diag::{Diagnostic, Severity};
use crate::geom::{placement_of, BBox, GeometryBackend, GeometryError, Handle};
use crate::insertion::{InsertionOrder, OrderOutcome};
use crate::ir::{ConnectorKind, Design};
use crate::mechanism::place;
use crate::part_plan::HingePrint;
use crate::spring::{SpringBindings, SpringMount};

const MAX_GROUPS: usize = 32;
const MAX_PROBES: usize = 2048;
const EPS: f64 = 1e-6;

struct Group {
    members: Vec<usize>,
    solid: Handle,
    bounds: BBox,
}

pub(crate) fn order(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    hinges: &[HingePrint],
    backend: &mut impl GeometryBackend,
) -> InsertionOrder {
    let n = graph.parts.len();
    let result = plan(design, graph, solved, hinges, backend);
    match result {
        Ok((order, withdrawals)) => InsertionOrder {
            outcome: OrderOutcome::Ordered,
            order,
            blocked: Vec::new(),
            detail:
                "each living-hinge print arrives pre-joined and bends clear from its relaxed pose"
                    .into(),
            chain_diagnostics: Vec::new(),
            withdrawals,
            maneuvers: Vec::new(),
            withdrawal_pre: Vec::new(),
            fastener_paths: Default::default(),
            rigid_paths: Default::default(),
            spring_steps: Vec::new(),
            subassemblies: Vec::new(),
            carries: Vec::new(),
            mounting_pose: None,
            threadings: Default::default(),
        },
        Err(d) => InsertionOrder {
            outcome: if d.severity == Severity::Error {
                OrderOutcome::Blocked
            } else {
                OrderOutcome::Indeterminate
            },
            order: Vec::new(),
            blocked: (0..n).collect(),
            detail: d.message.clone(),
            chain_diagnostics: vec![d],
            withdrawals: Vec::new(),
            maneuvers: Vec::new(),
            withdrawal_pre: Vec::new(),
            fastener_paths: Default::default(),
            rigid_paths: Default::default(),
            spring_steps: Vec::new(),
            subassemblies: Vec::new(),
            carries: Vec::new(),
            mounting_pose: None,
            threadings: Default::default(),
        },
    }
}

type Plan = (Vec<usize>, Vec<Option<[f64; 3]>>);

fn plan(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    hinges: &[HingePrint],
    backend: &mut impl GeometryBackend,
) -> Result<Plan, Diagnostic> {
    let n = graph.parts.len();
    let first = hinges
        .first()
        .and_then(|g| design.spring_sites.get(g.site.0));
    let diagnostic = |why: String, code| {
        if let Some(site) = first {
            site.diagnostic(design, why, code)
        } else {
            Diagnostic::warning(why, crate::span::Span::new(0, 0)).with_code(code)
        }
    };
    let unsupported = |why: &str| diagnostic(why.into(), "W0832");
    let measure = |e: GeometryError| diagnostic(e.message, "W0832");
    let bindings = SpringBindings::new(design, graph);
    if n > MAX_GROUPS
        || !solved.disconnected.is_empty()
        || design.spring_sites.iter().any(|s| {
            !matches!(s.mount, SpringMount::Flexure { .. })
                && !matches!(bindings.resolve(s), Ok(None))
        })
        || graph.edges.iter().any(|e| {
            !design.connectors.get(e.connector).is_some_and(|c| {
                matches!(c.kind, ConnectorKind::Flexure { .. } | ConnectorKind::Glued)
            })
        })
    {
        return Err(unsupported("pre-joined insertion can prove straight moves through bonded assemblies within its member budget"));
    }
    let lowered =
        crate::geom::lower_with_placements_with_warnings(design, backend).map_err(|d| {
            d.into_iter()
                .next()
                .unwrap_or_else(|| unsupported("finished mounting bodies are unavailable"))
        })?;
    let handles: Vec<_> = graph
        .parts
        .iter()
        .map(|p| placement_of(&lowered.placements, p.shape))
        .collect::<Option<_>>()
        .ok_or_else(|| unsupported("a finished mounting body is missing"))?;
    let mark = backend.arena_mark();
    let result = (|| {
        let mut group_at = vec![None; n];
        let mut groups = Vec::new();
        // Prebend each incoming print in free space, before any other members
        // are installed. Loads and stops apply to the operating pose.
        let mut relaxed = design.clone();
        relaxed.applied_loads.clear();
        relaxed.spring_stops.clear();
        for &hinge in hinges {
            hinge.lower_relaxed(&relaxed, backend).map_err(|d| {
                d.into_iter()
                    .next()
                    .unwrap_or_else(|| unsupported("the relaxed print is unavailable"))
            })?;
            let indices = [hinge.members.a, hinge.members.b];
            let edge = graph
                .edges
                .iter()
                .find(|e| {
                    (e.a, e.b) == (hinge.members.a, hinge.members.b)
                        && design
                            .connectors
                            .get(e.connector)
                            .is_some_and(|c| matches!(c.kind, ConnectorKind::Flexure { .. }))
                })
                .ok_or_else(|| unsupported("a living-hinge connector is unavailable"))?;
            let subgraph = AssemblyGraph {
                parts: hinge
                    .shapes
                    .into_iter()
                    .enumerate()
                    .map(|(index, shape)| SubPart { shape, index })
                    .collect(),
                edges: vec![AssemblyEdge {
                    a: 0,
                    b: 1,
                    connector: edge.connector,
                }],
                dangling: Vec::new(),
            };
            let subpose = SolveResult {
                placements: indices.map(|i| solved.placement(i)).to_vec(),
                disconnected: Vec::new(),
                redundant_connectors: Vec::new(),
                coords: solved.coords.clone(),
            };
            let bodies = indices.map(|i| handles.get(i).copied());
            let nominal = crate::spring_pose::resolve_poses(&relaxed, &subgraph, &subpose);
            let p = nominal
                .general
                .iter()
                .find(|p| p.site == hinge.site)
                .ok_or_else(|| {
                    nominal.diagnostics.into_iter().next().unwrap_or_else(|| {
                        unsupported("the free-space living-hinge pose could not be resolved")
                    })
                })?;
            super::sweep::certify(
                &relaxed,
                &subgraph,
                &subpose,
                &bodies,
                hinge.site,
                [0.0_f64.min(p.length), 0.0_f64.max(p.length)],
                backend,
            )?;
            let [Some(a), Some(b)] = bodies else {
                return Err(unsupported("the finished living-hinge halves are missing"));
            };
            let web = p.lower_world(&relaxed, backend)?;
            let solid = backend.compound(&[a, web, b]).map_err(measure)?;
            let bounds = backend.measure_bbox_tight(solid).map_err(measure)?;
            let mut members = indices.to_vec();
            members.sort_unstable();
            for &m in &members {
                let slot = group_at
                    .get_mut(m)
                    .ok_or_else(|| unsupported("missing living-hinge member"))?;
                if slot.replace(groups.len()).is_some() {
                    return Err(unsupported("overlapping living-hinge print groups"));
                }
            }
            groups.push(Group {
                members,
                solid,
                bounds,
            });
        }
        for (i, (&solid, slot)) in handles.iter().zip(&mut group_at).enumerate() {
            if slot.is_none() {
                let bounds = backend.measure_bbox_tight(solid).map_err(measure)?;
                *slot = Some(groups.len());
                groups.push(Group {
                    members: vec![i],
                    solid,
                    bounds,
                });
            }
        }
        let ground = group_at
            .first()
            .copied()
            .flatten()
            .ok_or_else(|| unsupported("missing mounting ground"))?;
        let mut present = vec![true; groups.len()];
        let mut removed = Vec::new();
        let mut withdrawals = vec![None; n];
        let mut budget = MAX_PROBES;
        for _ in 1..groups.len() {
            let mut next = None;
            for (i, g) in groups
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != ground && present.get(*i) == Some(&true))
            {
                // In reverse, keep a bonded path from every remaining print to the base.
                let mut reached = vec![false; groups.len()];
                if let Some(slot) = reached.get_mut(ground) {
                    *slot = true;
                }
                let mut axes = Vec::new();
                for e in &graph.edges {
                    let Some((a, b)) = group_at
                        .get(e.a)
                        .copied()
                        .flatten()
                        .zip(group_at.get(e.b).copied().flatten())
                    else {
                        continue;
                    };
                    if a == b
                        || present.get(a) != Some(&true)
                        || present.get(b) != Some(&true)
                        || (a != i && b != i)
                    {
                        continue;
                    }
                    if let Some(conn) = design.connectors.get(e.connector) {
                        if let Some(frame) = crate::assembly::world_interface_frame(
                            design, graph, solved, conn.a, e.a,
                        ) {
                            let z = frame.z_axis();
                            axes.extend([z, z.map(|v| -v)]);
                        }
                    }
                }
                for _ in 1..groups.len() {
                    for e in &graph.edges {
                        let Some((a, b)) = group_at
                            .get(e.a)
                            .copied()
                            .flatten()
                            .zip(group_at.get(e.b).copied().flatten())
                        else {
                            continue;
                        };
                        if a != i
                            && b != i
                            && present.get(a) == Some(&true)
                            && present.get(b) == Some(&true)
                            && (reached.get(a) == Some(&true) || reached.get(b) == Some(&true))
                        {
                            for m in [a, b] {
                                if let Some(out) = reached.get_mut(m) {
                                    *out = true;
                                }
                            }
                        }
                    }
                }
                if present
                    .iter()
                    .enumerate()
                    .any(|(j, &p)| p && j != i && reached.get(j) != Some(&true))
                {
                    continue;
                }
                let obstacles: Vec<_> = groups
                    .iter()
                    .enumerate()
                    .filter_map(|(j, g)| (j != i && present.get(j) == Some(&true)).then_some(g))
                    .collect();
                for axis in axes {
                    let reach = projected(g.bounds, axis)[0];
                    let far = obstacles
                        .iter()
                        .map(|g| projected(g.bounds, axis)[1])
                        .fold(reach, f64::max);
                    let distance = (far - reach).max(0.0) + 1.0;
                    if clears(backend, g, &obstacles, axis, distance, &mut budget)
                        .map_err(measure)?
                    {
                        next = Some((i, axis));
                        break;
                    }
                    if budget == 0 {
                        break;
                    }
                }
                if next.is_some() || budget == 0 {
                    break;
                }
            }
            let Some((i, axis)) = next else {
                return Err(unsupported("no certified straight insertion for the pre-joined print groups within the mounting budget"));
            };
            if let Some(out) = present.get_mut(i) {
                *out = false;
            }
            if let Some(m) = groups.get(i).and_then(|g| g.members.first()) {
                if let Some(out) = withdrawals.get_mut(*m) {
                    *out = Some(axis);
                }
            }
            removed.push(i);
        }
        let order = std::iter::once(ground)
            .chain(removed.into_iter().rev())
            .filter_map(|i| groups.get(i))
            .flat_map(|g| g.members.iter().copied())
            .collect();
        Ok((order, withdrawals))
    })();
    backend.arena_truncate(mark).map_err(measure)?;
    result
}

fn projected(b: BBox, axis: [f64; 3]) -> [f64; 2] {
    let mut bounds = [0.0; 2];
    for (i, a) in axis.into_iter().enumerate() {
        let [lo, hi] = [a * b.min[i], a * b.max[i]];
        bounds[0] += lo.min(hi);
        bounds[1] += lo.max(hi);
    }
    bounds
}

/// A separating plane at seating persists in the withdrawal direction.
/// For other pairs, certify separation from the midpoint using the exact
/// 1 mm/mm translation bound, or leave the contact unresolved.
fn clears(
    backend: &mut impl GeometryBackend,
    moving: &Group,
    others: &[&Group],
    axis: [f64; 3],
    distance: f64,
    budget: &mut usize,
) -> Result<bool, GeometryError> {
    let x = projected(moving.bounds, axis)[0];
    for other in others {
        if x >= projected(other.bounds, axis)[1] {
            continue;
        }
        // A tight box measured in the withdrawal frame can expose a
        // contact plane that projecting the world box could not establish.
        let [x, y, z] = axis;
        let radial = x.hypot(y);
        let turn = if radial == 0.0 {
            Transform::rotation(
                1.0,
                0.0,
                0.0,
                if z < 0.0 { std::f64::consts::PI } else { 0.0 },
            )
        } else {
            Transform::rotation(-y / radial, x / radial, 0.0, -radial.atan2(z))
        };
        if let Some(turn) = turn {
            let mark = backend.arena_mark();
            let measure = (|| {
                let a = place(backend, moving.solid, &turn)?;
                let b = place(backend, other.solid, &turn)?;
                Ok::<_, GeometryError>(
                    backend.measure_bbox_tight(a)?.min[2] >= backend.measure_bbox_tight(b)?.max[2],
                )
            })();
            backend.arena_truncate(mark)?;
            if measure? {
                continue;
            }
        }
        let mut work = vec![(0.0, distance)];
        while let Some((lo, hi)) = work.pop() {
            if *budget == 0 {
                return Ok(false);
            }
            *budget -= 1;
            let mid = lo + (hi - lo) / 2.0;
            let [x, y, z] = axis.map(|v| v * mid);
            let mark = backend.arena_mark();
            let separation = backend
                .translate(moving.solid, x, y, z)
                .and_then(|h| backend.separation(h, other.solid));
            backend.arena_truncate(mark)?;
            let gap = separation?;
            if gap > (hi - lo) / 2.0 + EPS {
                continue;
            }
            if gap <= EPS || hi - lo <= EPS {
                return Ok(false);
            }
            work.extend([(mid, hi), (lo, mid)]);
        }
    }
    Ok(true)
}
