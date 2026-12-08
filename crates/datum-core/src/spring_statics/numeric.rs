//! Dense, deterministic active-set linear algebra. Row order is source order.

use super::RANK_TOL;

pub(super) fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

pub(super) fn inf_norm(a: &[f64]) -> f64 {
    a.iter().fold(0.0_f64, |m, v| m.max(v.abs()))
}

fn norm(a: &[f64]) -> f64 {
    a.iter().fold(0.0_f64, |m, v| m.hypot(*v))
}

pub(super) fn add_scaled(x: &mut [f64], y: &[f64], scale: f64) {
    for (x, y) in x.iter_mut().zip(y) {
        *x += scale * y;
    }
}

pub(super) struct Linearization {
    pub gradient: Vec<f64>,
    pub force_scale: f64,
    pub equality: Vec<Vec<f64>>,
    pub stops: Vec<Vec<f64>>,
    pub angular: Vec<Vec<[f64; 3]>>,
}

impl Linearization {
    pub fn new(n: usize, equalities: usize, stops: usize, loads: usize) -> Self {
        Self {
            gradient: vec![0.0; n],
            force_scale: 0.0,
            equality: vec![vec![0.0; n]; equalities],
            stops: vec![vec![0.0; n]; stops],
            angular: vec![vec![[0.0; 3]; n]; loads],
        }
    }

    pub fn is_finite(&self) -> bool {
        self.gradient
            .iter()
            .chain(self.equality.iter().flatten())
            .chain(self.stops.iter().flatten())
            .all(|v| v.is_finite())
    }
}

/// Orthonormal axes of the rows added so far, by modified Gram–Schmidt.
///
/// Constraint Jacobians of large assemblies are sparse (a loop's rows touch only the
/// coordinates on its path), so each axis also keeps the indices of its nonzero entries,
/// and a projection runs over those alone. That is the dense computation exactly: a term
/// `x·0` adds a zero, which leaves every nonzero partial sum unchanged (only the sign of
/// an exact zero result may differ, and no decision reads that sign).
#[derive(Default)]
pub(super) struct Basis {
    axes: Vec<Vec<f64>>,
    support: Vec<Vec<usize>>,
    selected: Vec<usize>,
}

/// `Σ x[i]·axis[i]` over the axis's nonzero entries, in index order.
fn sparse_dot(x: &[f64], axis: &[f64], support: &[usize]) -> f64 {
    support.iter().map(|&i| x[i] * axis[i]).sum()
}

impl Basis {
    pub fn new(rows: &[&[f64]]) -> Self {
        let mut basis = Self::default();
        for (i, row) in rows.iter().enumerate() {
            if basis.add(row) {
                basis.selected.push(i);
            }
        }
        basis
    }

    fn add(&mut self, row: &[f64]) -> bool {
        let mut free = row.to_vec();
        self.project(&mut free);
        let length = norm(&free);
        if length <= RANK_TOL * norm(row).max(1.0) {
            return false;
        }
        let axis: Vec<f64> = free.into_iter().map(|x| x / length).collect();
        self.support
            .push((0..axis.len()).filter(|&i| axis[i] != 0.0).collect());
        self.axes.push(axis);
        true
    }

    pub fn rank(&self) -> usize {
        self.axes.len()
    }

    pub fn project(&self, x: &mut [f64]) {
        // Reorthogonalize to avoid artificially independent redundant rows.
        for _ in 0..2 {
            for (axis, support) in self.axes.iter().zip(&self.support) {
                let scale = -sparse_dot(x, axis, support);
                for &i in support {
                    x[i] += scale * axis[i];
                }
            }
        }
    }

    pub fn null(&self, n: usize) -> Vec<Vec<f64>> {
        let mut basis = Self {
            axes: self.axes.clone(),
            support: self.support.clone(),
            selected: Vec::new(),
        };
        for i in 0..n {
            let axis: Vec<_> = (0..n).map(|j| f64::from(i == j)).collect();
            basis.add(&axis);
        }
        basis.axes.into_iter().skip(self.rank()).collect()
    }

    /// The minimum-norm linearized correction of the independent constraints.
    pub fn correction(&self, rows: &[&[f64]], residuals: &[f64], n: usize) -> Option<Vec<f64>> {
        let mut delta = vec![0.0; n];
        for (&i, axis) in self.selected.iter().zip(&self.axes) {
            let row = rows.get(i)?;
            let target = -residuals.get(i)? - dot(row, &delta);
            add_scaled(&mut delta, axis, target / dot(row, axis));
        }
        Some(delta)
    }

    /// Least-squares multipliers for the independent rows, all dependent rows
    /// set to zero. Return the component of the gradient left unexplained.
    pub fn multipliers(&self, rows: &[&[f64]], gradient: &[f64]) -> Option<(Vec<f64>, Vec<f64>)> {
        let mut balance = gradient.to_vec();
        let mut lambda = vec![0.0; rows.len()];
        for (&i, axis) in self.selected.iter().zip(&self.axes).rev() {
            let row = rows.get(i)?;
            let value = dot(&balance, axis) / dot(row, axis);
            *lambda.get_mut(i)? = value;
            add_scaled(&mut balance, row, -value);
        }
        Some((lambda, balance))
    }

    pub fn unique(&self, rows: &[&[f64]], i: usize) -> bool {
        self.selected.contains(&i)
            && Self::new(
                &rows
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != i)
                    .map(|(_, row)| *row)
                    .collect::<Vec<_>>(),
            )
            .rank()
                < self.rank()
    }
}

pub(super) fn symmetrize(matrix: &mut [Vec<f64>]) {
    let original = matrix.to_vec();
    for (i, row) in matrix.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            if let Some(other) = original.get(j).and_then(|r| r.get(i)) {
                *v = (*v + other) / 2.0;
            }
        }
    }
}

/// A symmetric diagonal-pivoted Schur test. Return the null space in free
/// coordinates when the matrix is positive semidefinite to working precision.
pub(super) fn semidefinite_null(matrix: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let n = matrix.len();
    let mut work = matrix.to_vec();
    let mut used = vec![false; n];
    let tol = RANK_TOL * matrix.iter().map(|r| inf_norm(r)).fold(1.0_f64, f64::max);
    let mut positive = Basis::default();
    for _ in 0..n {
        let remaining = work
            .iter()
            .zip(&used)
            .enumerate()
            .filter(|(_, (_, used))| !**used)
            .filter_map(|(i, (r, _))| r.get(i).map(|&v| (i, v)));
        let (pivot, value) = remaining
            .clone()
            .max_by(|a, b| a.1.total_cmp(&b.1).then_with(|| b.0.cmp(&a.0)))?;
        if remaining.clone().any(|(_, v)| v < -tol) {
            return None;
        }
        if value <= tol {
            // A PSD remainder with zero diagonals must have zero off-diagonals.
            let nonzero = work
                .iter()
                .zip(&used)
                .filter(|(_, u)| !**u)
                .any(|(r, _)| r.iter().zip(&used).any(|(v, u)| !u && v.abs() > tol));
            return (!nonzero).then(|| positive.null(n));
        }
        let axis = work.get(pivot)?.clone();
        positive.add(&axis);
        *used.get_mut(pivot)? = true;
        for ((row, is_used), &entry) in work.iter_mut().zip(&used).zip(&axis) {
            if !is_used {
                add_scaled(row, &axis, -entry / value);
            }
        }
    }
    Some(Vec::new())
}
