//! Two-level preconditioned CG for large quadratic-tetrahedron systems. The
//! coarse space is the nested linear displacement field on the same mesh.
//! A Galerkin coarse solve captures the low-energy (bending and rigid) modes;
//! local block relaxation smooths the remaining quadratic displacement error.

use super::failure;
use crate::{FemError, TetMesh};
use datum_cudss::{RefinedSolution, RELATIVE_RESIDUAL};
use fieldcraft_model::progress;
use fieldcraft_solver::cholesky::{Factor, UpperColumns};
use fieldcraft_solver::sparse::Csr;
use rayon::prelude::*;

pub(super) const LARGE_EQUATIONS: usize = 180_000;
const MAX_ITERATIONS: usize = 2048;

const EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];

struct Interpolation {
    /// Each fine translation is the mean of two coarse values. At a coarse
    /// translation both indices are identical.
    parents: Vec<[u32; 2]>,
    /// Original nodal DOF represented by each independent coarse value.
    coarse_dofs: Vec<usize>,
}

impl Interpolation {
    fn new(mesh: &TetMesh, eq_dof: &[usize]) -> Result<Self, FemError> {
        let missing = u32::MAX;
        let mut endpoints = vec![None; mesh.nodes.len()];
        for tet in &mesh.elements {
            for (edge, (a, b)) in EDGES.iter().copied().enumerate() {
                let mid = tet[edge + 4] as usize;
                endpoints[mid] = Some([tet[a], tet[b]]);
            }
        }
        let mut free = vec![false; mesh.nodes.len() * 3];
        for &dof in eq_dof {
            *free
                .get_mut(dof)
                .ok_or_else(|| failure("unknown original translation in reduced system"))? = true;
        }
        let mut ids = vec![missing; free.len()];
        let mut coarse_dofs = Vec::new();
        // Keep a midpoint independent if a corner is eliminated by a fixture
        // or multipoint tie, or its geometry curves away from the straight
        // edge. Thus every piecewise rigid body motion remains representable
        // on the coarse grid, including at a nonconforming assembly tie.
        for &dof in eq_dof {
            let node = dof / 3;
            let d = dof % 3;
            let interpolates = endpoints[node].is_some_and(|[a, b]| {
                let (a, b) = (a as usize, b as usize);
                let pa = mesh.nodes[a];
                let pb = mesh.nodes[b];
                let pm = mesh.nodes[node];
                free[3 * a + d]
                    && free[3 * b + d]
                    && (0..3).all(|c| {
                        let scale = pa[c].abs().max(pb[c].abs()).max(1.0);
                        (pm[c] - (pa[c] + pb[c]) * 0.5).abs() <= 1e-11 * scale
                    })
            });
            if !interpolates {
                ids[dof] = coarse_dofs.len() as u32;
                coarse_dofs.push(dof);
            }
        }
        let parents = eq_dof
            .iter()
            .map(|&dof| {
                let own = ids[dof];
                if own != missing {
                    return Ok([own, own]);
                }
                let [a, b] = endpoints[dof / 3].ok_or_else(|| failure("missing Tet10 edge"))?;
                let p = [ids[3 * a as usize + dof % 3], ids[3 * b as usize + dof % 3]];
                if p.contains(&missing) {
                    return Err(failure("invalid quadratic tetrahedron edge connectivity"));
                }
                Ok(p)
            })
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self {
            parents,
            coarse_dofs,
        })
    }

    fn transpose(&self) -> Vec<Vec<u32>> {
        let mut t = vec![Vec::new(); self.coarse_dofs.len()];
        for (i, p) in self.parents.iter().enumerate() {
            for &j in p {
                t[j as usize].push(i as u32);
            }
        }
        t
    }
}

/// Form Pᵀ K P row by row. One row accumulator per worker bounds temporary
/// storage independently of the size of the fine matrix. Each row accumulates
/// fine contributions in index order for deterministic arithmetic.
fn galerkin(k: &Csr, interp: &Interpolation) -> Result<Csr, FemError> {
    let n = interp.coarse_dofs.len();
    let transpose = interp.transpose();
    let token = progress::current();
    let groups: Result<Vec<_>, FemError> = transpose
        .par_chunks(1024)
        .enumerate()
        .map(|(chunk, rows)| {
            let mut values = vec![0.0; n];
            let mut marked = vec![usize::MAX; n];
            let mut keys = Vec::new();
            let mut out = Vec::with_capacity(rows.len());
            for (local, fine_rows) in rows.iter().enumerate() {
                let row = chunk * 1024 + local;
                if local % 128 == 0 {
                    if let Some(t) = &token {
                        t.check().map_err(failure)?;
                    }
                }
                keys.clear();
                for &i in fine_rows {
                    let (cols, vs) = k.row(i as usize);
                    for (&j, &v) in cols.iter().zip(vs) {
                        for &c in &interp.parents[j] {
                            let c = c as usize;
                            if marked[c] != row {
                                marked[c] = row;
                                values[c] = 0.0;
                                keys.push(c);
                            }
                            values[c] += 0.25 * v;
                        }
                    }
                }
                keys.sort_unstable();
                out.push(keys.iter().map(|&c| (c, values[c])).collect::<Vec<_>>());
            }
            Ok(out)
        })
        .collect();
    let groups = groups?;
    let count = groups.iter().flatten().map(Vec::len).sum();
    let mut coarse = Csr {
        n,
        ptr: vec![0],
        idx: Vec::with_capacity(count),
        val: Vec::with_capacity(count),
    };
    for row in groups.into_iter().flatten() {
        for (j, v) in row {
            coarse.idx.push(j);
            coarse.val.push(v);
        }
        coarse.ptr.push(coarse.idx.len());
    }
    coarse.mirror_lower();
    Ok(coarse)
}

/// Reorder coarse translations in node blocks. A multilevel separator sees
/// the actual condensed couplings across member interfaces and folds; a plane
/// cutting the coordinates alone can create enormous dense fronts.
fn order_coarse(k: Csr, interp: &mut Interpolation) -> Result<Csr, FemError> {
    let mut by_node = std::collections::BTreeMap::<usize, usize>::new();
    let mut block = Vec::with_capacity(k.n);
    let mut blocks = Vec::<Vec<usize>>::new();
    for (i, &dof) in interp.coarse_dofs.iter().enumerate() {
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
    for dofs in &blocks {
        neighbours.clear();
        for &i in dofs {
            neighbours.extend(k.row(i).0.iter().map(|&j| block[j] as i32));
        }
        neighbours.sort_unstable();
        neighbours.dedup();
        idx.extend_from_slice(&neighbours);
        ptr.push(
            i32::try_from(idx.len())
                .map_err(|_| failure("coarse node graph exceeds 32-bit indexing"))?,
        );
    }
    let pattern = feral_metis::CscPattern {
        n: blocks.len(),
        col_ptr: &ptr,
        row_idx: &idx,
    };
    let order = feral_metis::metis_order(&pattern)
        .map_err(|e| failure(format!("coarse ordering: {e:?}")))?;
    let order: Vec<_> = order
        .iter()
        .flat_map(|&node| blocks[node as usize].iter().copied())
        .collect();
    let mut position = vec![0; k.n];
    for (new, &old) in order.iter().enumerate() {
        position[old] = new;
    }
    for p in &mut interp.parents {
        *p = p.map(|i| position[i as usize] as u32);
    }
    let mut ordered = Csr {
        n: k.n,
        ptr: vec![0],
        idx: Vec::with_capacity(k.idx.len()),
        val: Vec::with_capacity(k.val.len()),
    };
    let mut row = Vec::new();
    for old in order {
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
    Ok(ordered)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.par_chunks(8192)
        .zip(b.par_chunks(8192))
        .map(|(a, b)| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>())
        .collect::<Vec<_>>()
        .into_iter()
        .sum()
}

/// Products K x, each row summed in column order whatever the storage. A solid's three
/// translations of a node couple alike, so three rows share one index per node: they are
/// summed together and read half the memory of the plain rows.
struct Product<'a> {
    k: &'a Csr,
    /// The node of every 3 × 3 block; `None` when some rows do not come in threes (a tie
    /// that eliminates one translation of a node).
    nodes: Option<Vec<u32>>,
}

/// Rows of one parallel piece of a product (a multiple of 3).
const PRODUCT_ROWS: usize = 1536;

impl<'a> Product<'a> {
    fn new(k: &'a Csr) -> Self {
        Self {
            k,
            nodes: node_columns(k),
        }
    }

    fn apply(&self, x: &[f64], out: &mut [f64]) {
        let k = self.k;
        let Some(nodes) = &self.nodes else {
            out.par_chunks_mut(PRODUCT_ROWS)
                .enumerate()
                .for_each(|(batch, y)| {
                    for (i, v) in y.iter_mut().enumerate() {
                        let (cols, vals) = k.row(batch * PRODUCT_ROWS + i);
                        *v = cols.iter().zip(vals).map(|(&j, &a)| a * x[j]).sum();
                    }
                });
            return;
        };
        let x = x.as_chunks::<3>().0;
        out.par_chunks_mut(PRODUCT_ROWS)
            .enumerate()
            .for_each(|(batch, y)| {
                for (i, y) in y.as_chunks_mut::<3>().0.iter_mut().enumerate() {
                    let row = batch * PRODUCT_ROWS + 3 * i;
                    let nodes = &nodes[k.ptr[row] / 9..k.ptr[row + 3] / 9];
                    let [a, b, c] = [row, row + 1, row + 2].map(|r| k.row(r).1.as_chunks::<3>().0);
                    // An empty f64 sum is -0.0: the same first addition as `Iterator::sum`.
                    let mut sum = [-0.0; 3];
                    for (((&node, a), b), c) in nodes.iter().zip(a).zip(b).zip(c) {
                        let x = &x[node as usize];
                        for d in 0..3 {
                            sum[0] += a[d] * x[d];
                            sum[1] += b[d] * x[d];
                            sum[2] += c[d] * x[d];
                        }
                    }
                    *y = sum;
                }
            });
    }
}

/// One entry per 3 × 3 block of `k`, row by row, when it is made of such blocks alone.
fn node_columns(k: &Csr) -> Option<Vec<u32>> {
    if !k.n.is_multiple_of(3) {
        return None;
    }
    let mut nodes = Vec::with_capacity(k.idx.len() / 9);
    for row in (0..k.n).step_by(3) {
        let columns = k.row(row).0;
        let (blocks, rest) = columns.as_chunks::<3>();
        if !rest.is_empty() || (1..3).any(|d| k.row(row + d).0 != columns) {
            return None;
        }
        for &[a, b, c] in blocks {
            if !a.is_multiple_of(3) || b != a + 1 || c != a + 2 {
                return None;
            }
            nodes.push(u32::try_from(a / 3).ok()?);
        }
    }
    Some(nodes)
}

pub(super) fn solve(
    k: &Csr,
    rhs: &mut [f64],
    mesh: &TetMesh,
    eq_dof: &[usize],
    limit: usize,
) -> Result<(), FemError> {
    if k.n != eq_dof.len() {
        return Err(failure("missing reduced DOF map"));
    }
    let mut interp = Interpolation::new(mesh, eq_dof)?;
    let coarse = order_coarse(galerkin(k, &interp)?, &mut interp)?;
    let fine_view = (&k.ptr[..], &k.idx[..], &k.val[..]);
    let coarse_view = (&coarse.ptr[..], &coarse.idx[..], &coarse.val[..]);
    let token = progress::current();
    if datum_cudss::try_two_level(fine_view, coarse_view, &interp.parents, rhs, limit, || {
        token.as_ref().is_some_and(|t| t.is_cancelled())
    })
    .map_err(failure)?
    {
        return Ok(());
    }

    let upper = UpperColumns::from_symmetric(&coarse);
    drop(coarse);
    let factor = Factor::new(&upper, limit)
        .map_err(|e| failure(format!("linear coarse stiffness factorization: {e:?}")))?;
    drop(upper);
    // Twelve nodes per block retain local coupling between translations and
    // adjacent edge nodes. Restricting the global SPD matrix to disjoint
    // principal blocks gives an SPD additive smoother. Normalize the small
    // blocks by their diagonal to keep the pivot test independent of units.
    const BLOCK: usize = 36;
    let diagonal = k.diagonal();
    if diagonal.iter().any(|d| !d.is_finite() || *d <= 0.) {
        return Err(failure("nonpositive stiffness diagonal"));
    }
    let scaling: Vec<_> = diagonal.into_iter().map(|d| d.sqrt().recip()).collect();
    let patches = (0..k.n.div_ceil(BLOCK))
        .into_par_iter()
        .map(|block| {
            let start = block * BLOCK;
            let end = (start + BLOCK).min(k.n);
            let mut m = fieldcraft_fem::dense::Matrix::zeros(end - start);
            for i in start..end {
                let (cols, vals) = k.row(i);
                let low = cols.partition_point(|j| *j < start);
                let high = cols.partition_point(|j| *j < end);
                for (&j, &v) in cols[low..high].iter().zip(&vals[low..high]) {
                    m.add(i - start, j - start, scaling[i] * v * scaling[j]);
                }
            }
            fieldcraft_fem::dense::Cholesky::new(&m).map_err(failure)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let product = Product::new(k);
    let transpose = interp.transpose();
    let mut c = vec![0.; transpose.len()];
    let mut r = rhs.to_vec();
    let mut delta = vec![0.; k.n];
    let mut x = RefinedSolution::new(k.n);
    let mut p = vec![0.; k.n];
    let mut z = vec![0.; k.n];
    let mut ap = vec![0.; k.n];
    let mut previous = 0.0;
    let norm = dot(rhs, rhs).sqrt();
    if norm == 0.0 {
        datum_cudss::record_cpu_iterations(0);
        return Ok(());
    }
    for iteration in 1..=MAX_ITERATIONS {
        progress::check().map_err(failure)?;
        c.par_iter_mut().zip(&transpose).for_each(|(v, terms)| {
            *v = 0.5 * terms.iter().map(|&i| r[i as usize]).sum::<f64>();
        });
        // The two parts of the preconditioner are independent; the coarse solve runs on one
        // thread, so the others solve the blocks meanwhile.
        let (coarse_solved, ()) = rayon::join(
            || factor.solve(&mut c),
            || {
                z.par_chunks_mut(BLOCK).enumerate().for_each(|(block, z)| {
                    let start = block * BLOCK;
                    for (j, v) in z.iter_mut().enumerate() {
                        *v = r[start + j] * scaling[start + j];
                    }
                    patches[block].solve(z);
                });
            },
        );
        coarse_solved.map_err(failure)?;
        z.par_iter_mut()
            .with_min_len(4096)
            .zip(&scaling)
            .zip(&interp.parents)
            .for_each(|((v, s), &[a, b])| {
                *v = *v * s + 0.5 * (c[a as usize] + c[b as usize]);
            });
        let rho = dot(&r, &z);
        if rho <= 0.0 || !rho.is_finite() {
            return Err(failure("nonpositive PCG preconditioner"));
        }
        let beta = if previous == 0.0 { 0.0 } else { rho / previous };
        p.par_iter_mut()
            .zip(&z)
            .for_each(|(p, z)| *p = z + beta * *p);
        product.apply(&p, &mut ap);
        let curvature = dot(&p, &ap);
        if curvature <= 0.0 || !curvature.is_finite() {
            return Err(failure("nonpositive curvature in stiffness matrix"));
        }
        let alpha = rho / curvature;
        delta
            .par_iter_mut()
            .zip(r.par_iter_mut())
            .zip(&p)
            .zip(&ap)
            .for_each(|(((x, r), p), ap)| {
                *x += alpha * p;
                *r -= alpha * ap;
            });
        previous = rho;
        if dot(&r, &r).sqrt() <= RELATIVE_RESIDUAL * norm {
            if x.refine(fine_view, &delta, rhs, &mut r, || {
                token.as_ref().is_some_and(|t| t.is_cancelled())
            })
            .map_err(failure)?
            {
                rhs.copy_from_slice(x.rounded());
                datum_cudss::record_cpu_iterations(iteration);
                return Ok(());
            }
            // Solve the recomputed residual as a correction to the retained
            // iterate. Starting from zero keeps these small updates intact.
            delta.fill(0.);
            previous = 0.0;
        }
    }
    Err(failure(format!("two-level PCG did not achieve relative residual {RELATIVE_RESIDUAL:e} in {MAX_ITERATIONS} iterations")))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tet() -> TetMesh {
        let corners = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let mut nodes = corners.to_vec();
        nodes.extend(
            EDGES.map(|(a, b)| std::array::from_fn(|d| 0.5 * (corners[a][d] + corners[b][d]))),
        );
        TetMesh {
            nodes,
            elements: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
        }
    }

    #[test]
    fn constrained_corners_preserve_rigid_rotations_in_the_coarse_space() {
        let mesh = tet();
        let eq: Vec<_> = (3..30).rev().collect(); // the first corner is constrained
        let p = Interpolation::new(&mesh, &eq).unwrap();
        let rigid = |d: usize| {
            let [x, y, z] = mesh.nodes[d / 3];
            [2. + z - y, 0.5 + x - 2. * z, -0.5 + 2. * y - x][d % 3]
        };
        for (&dof, &[a, b]) in eq.iter().zip(&p.parents) {
            assert_eq!(
                rigid(dof),
                0.5 * (rigid(p.coarse_dofs[a as usize]) + rigid(p.coarse_dofs[b as usize]))
            );
        }
    }

    // Value: protects=the product of the iterative solver is the same bit for bit whether the
    // rows are summed three at a time or one at a time (the solution's last digits depend on
    // it); fails_when=a block's values are taken from the wrong row or column, the terms are
    // added in another order, or a matrix with a lone eliminated translation is read as 3 x 3
    // blocks; no_claim=the speed.
    #[test]
    fn node_rows_give_the_plain_row_product_bit_for_bit() {
        // Rows of 3 x 3 blocks with a pattern and values that depend on row and column; the
        // second matrix lacks one translation, so its rows no longer come in threes.
        let value = |i: usize, j: usize| ((i * 31 + j * 17) % 23) as f64 / 7.0 - 1.3;
        let build = |keep: &dyn Fn(usize) -> bool| {
            let dofs: Vec<usize> = (0..3 * PRODUCT_ROWS + 9).filter(|&d| keep(d)).collect();
            let mut k = Csr {
                n: dofs.len(),
                ptr: vec![0],
                idx: Vec::new(),
                val: Vec::new(),
            };
            for &i in &dofs {
                for (at, &j) in dofs.iter().enumerate() {
                    if (i / 3).abs_diff(j / 3) % 97 < 2 {
                        k.idx.push(at);
                        k.val.push(value(i, j));
                    }
                }
                k.ptr.push(k.idx.len());
            }
            k
        };
        for (k, blocks) in [(build(&|_| true), true), (build(&|d| d != 40), false)] {
            let product = Product::new(&k);
            assert_eq!(product.nodes.is_some(), blocks);
            let x: Vec<f64> = (0..k.n).map(|i| (i as f64 * 0.37).sin()).collect();
            let mut got = vec![0.0; k.n];
            product.apply(&x, &mut got);
            for (i, got) in got.iter().enumerate() {
                let (cols, vals) = k.row(i);
                let want: f64 = cols.iter().zip(vals).map(|(&j, &a)| a * x[j]).sum();
                assert_eq!(got.to_bits(), want.to_bits(), "row {i}");
            }
        }
    }

    /// The graph Laplacian has positive diagonal and three rigid translation
    /// modes. Its nullspace must be detected even when the load is zero.
    #[test]
    fn an_unrestrained_body_with_zero_load_is_singular() {
        let mesh = tet();
        let mut k = Csr {
            n: 30,
            ptr: vec![0],
            idx: Vec::new(),
            val: Vec::new(),
        };
        for i in 0..30 {
            for j in (i % 3..30).step_by(3) {
                k.idx.push(j);
                k.val.push(if i == j { 9.0 } else { -1.0 });
            }
            k.ptr.push(k.idx.len());
        }
        let eq: Vec<_> = (0..30).collect();
        let result = solve(&k, &mut [0.; 30], &mesh, &eq, 100_000);
        assert!(
            result.is_err(),
            "a singular stiffness accepted zero residual"
        );
    }
}
