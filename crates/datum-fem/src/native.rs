//! Native FieldCraft adapter. Datum owns load integration, material assignment and
//! stress recovery. Its 10-node solid kernels use consistent N, mm and MPa units.

mod two_level;

use std::fmt;
use std::sync::mpsc;
use std::time::{Duration, Instant};

use fieldcraft_fem::{DofLayout, DofSet, Elasticity, Formulation, Solid};
use fieldcraft_model::{progress, ElementKind};
use fieldcraft_solver::cholesky::{Factor, FactorError, UpperColumns};
use fieldcraft_solver::ordering::{fill, graph_dissection, nested_dissection};
use fieldcraft_solver::sparse::{Csr, NodeGraph};
use rayon::prelude::*;

use crate::case::ResolvedCase;
use crate::error::{FemError, Stage};
use crate::geom::Vec3;
use crate::material::{level_fraction, Material, PrintModel, SHELL_SAMPLES};
use crate::mesh::TetMesh;

/// Keep at most 4096 local stiffness matrices (30 × 30 doubles apiece) alive
/// between parallel integration and deterministic assembly.
const ELEMENT_BATCH: usize = 4096;

fn failure(detail: impl fmt::Display) -> FemError {
    FemError::SolverFailed {
        detail: format!("FieldCraft: {detail}"),
    }
}

/// A scoped timer signals FieldCraft's cooperative cancellation points. All work
/// (including the timer) has finished by the time the result is returned.
pub(crate) fn bounded<T>(
    timeout: Duration,
    solve: impl FnOnce() -> Result<T, FemError>,
) -> Result<T, FemError> {
    let start = Instant::now();
    let before = datum_cudss::usage();
    let progress = progress::Progress::new();
    let result = std::thread::scope(|scope| {
        let (finished, wait) = mpsc::channel::<()>();
        let token = progress.clone();
        std::thread::Builder::new()
            .name("fem-timeout".into())
            .spawn_scoped(scope, move || {
                if wait.recv_timeout(timeout) == Err(mpsc::RecvTimeoutError::Timeout) {
                    token.cancel();
                }
            })
            .map_err(|e| FemError::io("start FEM deadline timer", e))?;
        let result = progress::scoped(Some(progress.clone()), solve);
        drop(finished);
        result
    });
    if progress.is_cancelled() || start.elapsed() >= timeout {
        Err(FemError::Timeout {
            stage: Stage::Solve,
            limit: timeout,
        })
    } else {
        result.map_err(|error| {
            if let FemError::SolverFailed { detail } = &error {
                if datum_cudss::usage().since(before).fallbacks > 0 {
                    if let Some(reason) = datum_cudss::last_fallback_reason() {
                        return FemError::SolverFailed {
                            detail: format!("{detail}; CUDA previously fell back: {reason}"),
                        };
                    }
                }
            }
            error
        })
    }
}

pub(crate) struct Fields {
    /// Displacements in mm, in datum node order.
    pub displacement: Vec<Vec3>,
    /// Six stress components in MPa at the four integration points of each tet.
    pub ip_stress: Vec<[[f64; 6]; 4]>,
}

/// Reorder the translations of `k` in node blocks (`dofs`: the original translation of every
/// row) and return the order with the reordered matrix. A multilevel separator sees the
/// actual condensed couplings across member interfaces and folds; a plane cutting the
/// coordinates, or an order found before the ties were condensed, can create enormous
/// dense fronts.
fn dissect(k: &Csr, dofs: &[usize]) -> Result<(Vec<usize>, Csr), FemError> {
    let mut by_node = std::collections::BTreeMap::<usize, usize>::new();
    let mut block = Vec::with_capacity(k.n);
    let mut blocks = Vec::<Vec<usize>>::new();
    for (i, &dof) in dofs.iter().enumerate() {
        let b = *by_node.entry(dof / 3).or_insert_with(|| {
            blocks.push(Vec::new());
            blocks.len() - 1
        });
        block.push(b);
        blocks[b].push(i);
    }
    let mut ptr = vec![0i32];
    let mut idx = Vec::new();
    let mut neighbours = Vec::new();
    for rows in &blocks {
        neighbours.clear();
        for &i in rows {
            neighbours.extend(k.row(i).0.iter().map(|&j| block[j] as i32));
        }
        neighbours.sort_unstable();
        neighbours.dedup();
        idx.extend_from_slice(&neighbours);
        ptr.push(
            i32::try_from(idx.len()).map_err(|_| failure("node graph exceeds 32-bit indexing"))?,
        );
    }
    let pattern = feral_metis::CscPattern {
        n: blocks.len(),
        col_ptr: &ptr,
        row_idx: &idx,
    };
    let order = feral_metis::metis_order(&pattern)
        .map_err(|e| failure(format!("elimination order: {e:?}")))?;
    let order: Vec<_> = order
        .iter()
        .flat_map(|&node| blocks[node as usize].iter().copied())
        .collect();
    let mut position = vec![0; k.n];
    for (new, &old) in order.iter().enumerate() {
        position[old] = new;
    }
    let mut ordered = Csr {
        n: k.n,
        ptr: vec![0],
        idx: Vec::with_capacity(k.idx.len()),
        val: Vec::with_capacity(k.val.len()),
    };
    let mut row = Vec::new();
    for &old in &order {
        let (cols, values) = k.row(old);
        row.clear();
        row.extend(cols.iter().zip(values).map(|(&j, &v)| (position[j], v)));
        row.sort_unstable_by_key(|&(j, _)| j);
        for &(j, v) in &row {
            ordered.idx.push(j);
            ordered.val.push(v);
        }
        ordered.ptr.push(ordered.idx.len());
    }
    Ok((order, ordered))
}

/// Solve on the selected backend. Large systems and over-budget CPU factors
/// use the quadratic-to-linear preconditioner on the original reduced system.
pub(crate) fn solve_spd(
    k: Csr,
    rhs: &mut [f64],
    max_factor_entries: usize,
    kind: datum_cudss::SolveKind,
    mesh: &TetMesh,
    eq_dof: &[usize],
) -> Result<(), FemError> {
    if k.n >= two_level::LARGE_EQUATIONS {
        return two_level::solve(&k, rhs, mesh, eq_dof, max_factor_entries);
    }
    if datum_cudss::try_solve(&k.ptr, &k.idx, &k.val, rhs, max_factor_entries, kind)
        .map_err(failure)?
        .is_some()
    {
        return Ok(());
    }
    let (order, ordered) = dissect(&k, eq_dof)?;
    let upper = UpperColumns::from_symmetric(&ordered);
    drop(ordered);
    let factor = match Factor::new(&upper, max_factor_entries) {
        Ok(factor) => factor,
        Err(FactorError::TooLarge { .. } | FactorError::OutOfMemory { .. }) => {
            drop(upper);
            return two_level::solve(&k, rhs, mesh, eq_dof, max_factor_entries);
        }
        Err(e) => return Err(failure(format!("stiffness factorization: {e:?}"))),
    };
    drop(k);
    drop(upper);
    let mut x: Vec<f64> = order.iter().map(|&i| rhs[i]).collect();
    factor.solve(&mut x).map_err(failure)?;
    for (&i, x) in order.iter().zip(x) {
        rhs[i] = x;
    }
    Ok(())
}

/// FieldCraft's `ordering::fill_reducing_order`, its two candidates worked out at the same
/// time: the nested dissection by coordinate planes or by the graph's levels, whichever
/// fills the factor less (the planes on a tie).
pub(crate) fn fill_reducing_order(nodes: &[Vec3], adjacency: &[Vec<usize>]) -> Vec<usize> {
    let filled = |order: Vec<usize>| (fill(adjacency, &order), order);
    let ((planes, by_planes), (levels, by_levels)) = rayon::join(
        || filled(nested_dissection(nodes, adjacency)),
        || filled(graph_dissection(adjacency)),
    );
    if levels < planes {
        by_levels
    } else {
        by_planes
    }
}

/// Homogeneous fixtures remove all three translations of a node. Build the
/// stiffness pattern directly on the remaining nodes, in fill-reducing order.
/// This avoids storing a second whole matrix just to eliminate fixed rows.
struct FreeNodes {
    index: Vec<Option<usize>>,
    graph: NodeGraph,
}

impl FreeNodes {
    fn new(mesh: &TetMesh, fixed: &[bool]) -> Result<Self, FemError> {
        let graph = NodeGraph::new(
            mesh.nodes.len(),
            mesh.elements.iter().map(|tet| tet.map(|n| n as usize)),
        );
        let free_dofs = 3 * fixed.iter().filter(|held| !**held).count();
        // cuDSS performs its own symbolic ordering. Avoid estimating the fill
        // of two CPU orderings on that path; a geometric order still bounds
        // CPU fill if automatic acceleration falls back after device setup.
        let order = if datum_cudss::prefers_gpu(free_dofs) {
            nested_dissection(&mesh.nodes, &graph.adjacency)
        } else {
            fill_reducing_order(&mesh.nodes, &graph.adjacency)
        };
        let mut index = vec![None; fixed.len()];
        let mut count = 0;
        for node in order {
            if !fixed[node] {
                index[node] = Some(count);
                count += 1;
            }
        }
        if count == 0 {
            return Err(failure("all nodes are fixed"));
        }
        let mut adjacency = vec![Vec::new(); count];
        for (node, neighbours) in graph.adjacency.into_iter().enumerate() {
            if let Some(row) = index[node] {
                adjacency[row] = neighbours.into_iter().filter_map(|j| index[j]).collect();
                adjacency[row].sort_unstable();
            }
        }
        Ok(Self {
            index,
            graph: NodeGraph { adjacency },
        })
    }

    /// The local 3×3 block occupies three consecutive columns in each Cartesian
    /// row. Fixed-node columns multiply prescribed zero displacement; fixed rows
    /// contribute only to the fixture reactions.
    fn add_stiffness(&self, k: &mut Csr, tet: &[u32; 10], local: &[f64]) {
        let nodes = tet.map(|n| self.index[n as usize]);
        for (a, row) in nodes.iter().enumerate() {
            let Some(r) = *row else {
                continue;
            };
            let neighbours = &self.graph.adjacency[r];
            for (b, col) in nodes.iter().enumerate() {
                let Some(c) = *col else {
                    continue;
                };
                // Every pair of nodes of this tet was inserted in the graph.
                let at = neighbours.partition_point(|node| *node < c) * 3;
                for d in 0..3 {
                    let dst = k.ptr[3 * r + d] + at;
                    let src = (3 * a + d) * 30 + 3 * b;
                    for e in 0..3 {
                        k.val[dst + e] += local[src + e];
                    }
                }
            }
        }
    }
}

fn stiffness(
    mesh: &TetMesh,
    levels: &[u8],
    materials: &[Elasticity],
    free: &FreeNodes,
    max_factor_entries: usize,
) -> Result<Csr, FemError> {
    let count = free.graph.adjacency.len();
    let layout = DofLayout::uniform(0..count as u32, DofSet::TRANSLATIONS);
    let entries = free.graph.entries(&layout);
    if entries > max_factor_entries / 2 {
        return Err(failure(format!("stiffness needs {entries} sparse entries")));
    }
    let mut k = free.graph.zero_matrix(&layout);
    for (batch, elements) in mesh.elements.chunks(ELEMENT_BATCH).enumerate() {
        progress::check().map_err(failure)?;
        let offset = batch * ELEMENT_BATCH;
        let matrices: Vec<_> = elements
            .par_iter()
            .with_min_len(16)
            .enumerate()
            .map(|(i, nodes)| {
                let xyz = nodes.map(|n| mesh.nodes[n as usize]);
                let solid = Solid::new(ElementKind::Tet10, &xyz, Formulation::Full)?;
                solid.stiffness(&materials[levels[offset + i] as usize])
            })
            .collect();
        for (nodes, matrix) in elements.iter().zip(matrices) {
            free.add_stiffness(&mut k, nodes, &matrix.map_err(failure)?.data);
        }
    }
    Ok(k)
}

pub(crate) fn solve(
    mesh: &TetMesh,
    levels: &[u8],
    case: &ResolvedCase,
    material: &Material,
    print: &PrintModel,
    timeout: Duration,
) -> Result<Fields, FemError> {
    bounded(timeout, || {
        let materials = (0..=SHELL_SAMPLES)
            .map(|k| {
                let young =
                    material.youngs_modulus * print.stiffness_ratio(level_fraction(k as u8));
                fieldcraft_fem::material::isotropic(young, material.poisson_ratio).map_err(failure)
            })
            .collect::<Result<Vec<_>, _>>()?;
        let limit = fieldcraft_solver::Limits::default().max_factor_entries;
        let free = FreeNodes::new(mesh, &case.fixed)?;
        let k = stiffness(mesh, levels, &materials, &free, limit)?;
        let mut rhs = vec![0.0; k.n];
        let FreeNodes { index, graph } = free;
        drop(graph);
        for &(node, force) in &case.nodal_forces {
            if let Some(row) = index[node as usize] {
                rhs[3 * row..3 * row + 3].copy_from_slice(&force);
            }
        }
        let mut eq_dof = vec![0; k.n];
        for (node, free) in index.iter().enumerate() {
            if let Some(i) = *free {
                for d in 0..3 {
                    eq_dof[3 * i + d] = 3 * node + d;
                }
            }
        }
        solve_spd(
            k,
            &mut rhs,
            limit,
            datum_cudss::SolveKind::Single,
            mesh,
            &eq_dof,
        )?;
        if rhs.iter().any(|v| !v.is_finite()) {
            return Err(failure("non-finite displacement in equilibrium solution"));
        }
        let displacement: Vec<_> = index
            .into_iter()
            .map(|i| match i {
                Some(i) => [rhs[3 * i], rhs[3 * i + 1], rhs[3 * i + 2]],
                None => [0.0; 3],
            })
            .collect();
        drop(rhs);
        // Recovery can write its compact result directly. Keeping only four
        // stress tensors per tet avoids allocating the solver's full nodal,
        // reaction, strain and rotation output for a solid.
        let token = progress::current();
        let ip_stress = mesh
            .elements
            .par_iter()
            .zip(levels)
            .with_min_len(32)
            .enumerate()
            .map(|(i, (nodes, &level))| {
                if i % 256 == 0 {
                    if let Some(token) = &token {
                        token.check().map_err(failure)?;
                    }
                }
                let xyz = nodes.map(|n| mesh.nodes[n as usize]);
                let u = nodes.map(|n| displacement[n as usize]);
                let solid =
                    Solid::new(ElementKind::Tet10, &xyz, Formulation::Full).map_err(failure)?;
                let points = solid
                    .stresses(&materials[level as usize], &u)
                    .map_err(failure)?;
                let [a, b, c, d] = points.as_slice() else {
                    return Err(failure("Tet10 requires four stress samples"));
                };
                let tensors = [a.stress, b.stress, c.stress, d.stress];
                if tensors.iter().flatten().any(|v| !v.is_finite()) {
                    return Err(failure("non-finite integration point stress"));
                }
                Ok(tensors)
            })
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Fields {
            displacement,
            ip_stress,
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A right unit tetrahedron under the exact linear displacement u = a x.
    /// The volume integral of grad(N) vanishes at each corner and equals
    /// V (grad(lambda_i) + grad(lambda_j)) at the midpoint of edge ij.
    /// These independently integrated loads exercise component order, shear
    /// sign, fixed-row elimination, units and the ten-node connectivity.
    #[test]
    fn tet10_reproduces_constant_normal_and_shear_stresses() {
        let corners = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
        let mut nodes = corners.to_vec();
        nodes.extend(
            edges.map(|(i, j)| std::array::from_fn(|k| (corners[i][k] + corners[j][k]) / 2.0)),
        );
        let mesh = TetMesh {
            nodes,
            elements: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
        };
        let gradient = [[-1., -1., -1.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let sigma = [[7.2, -1.6, 4.8], [-1.6, 2.4, 0.], [4.8, 0., 2.4]];
        let mut case = ResolvedCase {
            fixed: mesh.nodes.iter().map(|p| p[0] == 0.0).collect(),
            nodal_forces: Vec::new(),
            fixture_facets: Vec::new(),
            fixtures: Vec::new(),
            forces: Vec::new(),
            selections: Vec::new(),
        };
        for (edge, (i, j)) in edges.into_iter().enumerate() {
            let node = 4 + edge;
            if !case.fixed[node] {
                let force = sigma.map(|row| {
                    (0..3)
                        .map(|k| row[k] * (gradient[i][k] + gradient[j][k]) / 6.0)
                        .sum()
                });
                case.nodal_forces.push((node as u32, force));
            }
        }
        let mat = Material {
            name: "patch".into(),
            youngs_modulus: 2000.,
            poisson_ratio: 0.25,
            tensile_strength_xy: 20.,
            tensile_strength_z: 20.,
        };
        let field = solve(
            &mesh,
            &[64],
            &case,
            &mat,
            &PrintModel::solid(),
            Duration::from_secs(30),
        )
        .unwrap();
        for (u, p) in field.displacement.iter().zip(&mesh.nodes) {
            for (got, a) in u.iter().zip([0.003, -0.002, 0.006]) {
                assert!((got - a * p[0]).abs() < 1e-12);
            }
        }
        for s in &field.ip_stress[0] {
            for (got, want) in s.iter().zip([7.2, 2.4, 2.4, -1.6, 4.8, 0.0]) {
                assert!((got - want).abs() < 1e-9);
            }
        }
    }

    // Value: protects=the elimination order (every last digit of a solution depends on it) is
    // the one FieldCraft chooses, whichever candidate wins; fails_when=the candidates are
    // compared the other way round, or a tie takes the graph's order; no_claim=the speed.
    #[test]
    fn the_order_is_the_one_fieldcraft_chooses() {
        // A flat plate of nodes (planes win) and the same nodes rolled up ten times
        // round (a plane cuts it many times: the graph's levels win).
        let (rows, columns) = (12, 400);
        let adjacency: Vec<Vec<usize>> = (0..rows * columns)
            .map(|v| {
                let (r, c) = (v / columns, v % columns);
                let near = |a: usize, n: usize| a.saturating_sub(1)..(a + 2).min(n);
                near(r, rows)
                    .flat_map(|r| near(c, columns).map(move |c| r * columns + c))
                    .collect()
            })
            .collect();
        let place = |f: &dyn Fn(f64, f64) -> Vec3| -> Vec<Vec3> {
            (0..rows * columns)
                .map(|v| f((v / columns) as f64, (v % columns) as f64))
                .collect()
        };
        let plate = place(&|r, c| [c, r, 0.0]);
        let roll = place(&|r, c| {
            let angle = 20.0 * std::f64::consts::PI * c / columns as f64;
            let radius = 5.0 + 0.01 * c;
            [radius * angle.cos(), radius * angle.sin(), 0.1 * r]
        });
        let mut chosen = Vec::new();
        for nodes in [&plate, &roll] {
            let order = fill_reducing_order(nodes, &adjacency);
            assert_eq!(
                order,
                fieldcraft_solver::ordering::fill_reducing_order(nodes, &adjacency)
            );
            chosen.push(order == nested_dissection(nodes, &adjacency));
        }
        assert_eq!(chosen, [true, false], "each candidate wins once");
    }

    #[test]
    fn tiny_timeout_expires_during_solve() {
        use crate::case::{resolve, FacetSelector, LoadCase, NoClassifier};
        use crate::mesh::{mesh_geometry, MeshOptions};
        use crate::solve::Limits;
        use crate::{Geometry, Toolchain};

        let tools = Toolchain::discover().expect("native solve timeout test needs Gmsh");
        let scratch = tempfile::tempdir().unwrap();
        let geometry = Geometry::GeoScript(
            "SetFactory(\"OpenCASCADE\");\nBox(1) = {0, 0, 0, 100, 10, 10};\n".into(),
        );
        let limits = Limits::default();
        let options = MeshOptions {
            size: 1.2,
            local: Vec::new(),
            curvature: None,
            element_cap: limits.element_cap,
            timeout: limits.timeout,
        };
        let mesh = mesh_geometry(&tools, &geometry, &options, scratch.path()).unwrap();
        let plane_x =
            |x: f64| FacetSelector::in_box([x - 1e-6, -1.0, -1.0], [x + 1e-6, 11.0, 11.0]);
        let case = LoadCase::new("tension").fix("root", plane_x(0.0)).force(
            "end",
            plane_x(100.0),
            [100.0, 0.0, 0.0],
        );
        let resolved = resolve(&case, &mesh, &mesh.boundary_facets(), &mut NoClassifier).unwrap();
        let material = Material {
            name: "PLA".into(),
            youngs_modulus: 3500.0,
            poisson_ratio: 0.35,
            tensile_strength_xy: 50.0,
            tensile_strength_z: 30.0,
        };
        let levels = vec![SHELL_SAMPLES as u8; mesh.elements.len()];

        // Start the short deadline only after Gmsh and load resolution finish.
        let timeout = Duration::from_millis(1);
        let result = solve(
            &mesh,
            &levels,
            &resolved,
            &material,
            &PrintModel::solid(),
            timeout,
        );
        let err = result.err().expect("native solve must exceed its deadline");
        assert_eq!(
            err,
            FemError::Timeout {
                stage: Stage::Solve,
                limit: timeout
            }
        );
        assert!(err.is_indeterminate());
    }

    #[test]
    fn deadline_cancels_the_active_fieldcraft_solve() {
        let timeout = Duration::from_millis(10);
        let result = bounded(timeout, || {
            let start = Instant::now();
            while progress::check().is_ok() {
                assert!(
                    start.elapsed() < Duration::from_secs(5),
                    "solver missed cancellation"
                );
                std::thread::sleep(Duration::from_millis(1));
            }
            Ok(())
        });
        assert_eq!(
            result,
            Err(FemError::Timeout {
                stage: Stage::Solve,
                limit: timeout
            })
        );
        assert!(progress::current().is_none());
    }
}
