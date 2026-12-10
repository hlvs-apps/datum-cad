//! Dense, deterministic active-set linear algebra. Row order is source order.

use super::RANK_TOL;

pub(super) fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

pub(super) fn inf_norm(a: &[f64]) -> f64 {
    a.iter().fold(0.0_f64, |m, v| m.max(v.abs()))
}

/// The Euclidean length, accumulated by `hypot` in index order. A zero entry is skipped:
/// `hypot(m, ±0) = |m|` (C99 Annex F), and the running `m` is never negative — the same
/// result, bit for bit, without a `hypot` per structural zero of a sparse row.
fn norm(a: &[f64]) -> f64 {
    a.iter()
        .filter(|v| **v != 0.0)
        .fold(0.0_f64, |m, v| m.hypot(*v))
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
    /// [`Self::equality_basis`], built on first use.
    equality_basis: std::sync::OnceLock<Basis>,
}

impl Linearization {
    pub fn new(n: usize, equalities: usize, stops: usize, loads: usize) -> Self {
        Self {
            gradient: vec![0.0; n],
            force_scale: 0.0,
            equality: vec![vec![0.0; n]; equalities],
            stops: vec![vec![0.0; n]; stops],
            angular: vec![vec![[0.0; 3]; n]; loads],
            equality_basis: std::sync::OnceLock::new(),
        }
    }

    /// The basis of the equality rows, in order — built once: every row set the solve
    /// factors starts with them (a force balance, the critical tangent, a branch probe),
    /// and grows from it ([`Self::basis_of`]).
    pub fn equality_basis(&self) -> &Basis {
        self.equality_basis.get_or_init(|| {
            Basis::new(&self.equality.iter().map(Vec::as_slice).collect::<Vec<_>>())
        })
    }

    /// The basis of `rows`, whose first `common` rows are the first `common` equality rows
    /// in order: the equality basis's prefix over them, grown by the rest — the same
    /// Gram–Schmidt steps [`Basis::new`] takes, so the same basis bit for bit.
    pub fn basis_of(&self, rows: &[&[f64]], common: usize) -> std::borrow::Cow<'_, Basis> {
        debug_assert!(rows
            .iter()
            .zip(&self.equality)
            .take(common)
            .all(|(row, equality)| std::ptr::eq(*row, equality.as_slice())));
        if common == 0 || common > rows.len() || common > self.equality.len() {
            return std::borrow::Cow::Owned(Basis::new(rows));
        }
        let equality = self.equality_basis();
        let basis = if common == rows.len() && common == self.equality.len() {
            std::borrow::Cow::Borrowed(equality)
        } else {
            std::borrow::Cow::Owned(equality.prefix(common).extended(rows, common))
        };
        // Debug builds check it against the basis built from scratch.
        debug_assert!(basis.same_bits(&Basis::new(rows)), "a grown basis differs");
        basis
    }

    /// Whether two linearizations are the same, bit for bit.
    #[cfg(any(test, debug_assertions))]
    pub fn same_bits(&self, other: &Self) -> bool {
        let rows = |r: &[Vec<f64>]| -> Vec<Vec<u64>> {
            r.iter()
                .map(|a| a.iter().map(|v| v.to_bits()).collect())
                .collect()
        };
        let angular = |r: &[Vec<[f64; 3]>]| -> Vec<Vec<u64>> {
            r.iter()
                .map(|a| a.iter().flatten().map(|v| v.to_bits()).collect())
                .collect()
        };
        self.gradient
            .iter()
            .map(|v| v.to_bits())
            .collect::<Vec<_>>()
            == other
                .gradient
                .iter()
                .map(|v| v.to_bits())
                .collect::<Vec<_>>()
            && self.force_scale.to_bits() == other.force_scale.to_bits()
            && rows(&self.equality) == rows(&other.equality)
            && rows(&self.stops) == rows(&other.stops)
            && angular(&self.angular) == angular(&other.angular)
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
///
/// A projection also skips, exactly, every axis none of whose nonzero entries meets a
/// nonzero entry of the vector ([`Basis::project`]): most of them, on a sparse Jacobian.
#[derive(Clone, Default)]
pub(super) struct Basis {
    axes: Vec<Vec<f64>>,
    support: Vec<Vec<usize>>,
    /// Each axis's support as a bit set, 64 coordinates a word; `None` for an axis with a
    /// non-finite entry, which is never skipped (`0·∞` is NaN).
    mask: Vec<Option<Vec<u64>>>,
    selected: Vec<usize>,
}

/// The bit set of `support` over `n` coordinates.
fn bit_set(support: &[usize], n: usize) -> Vec<u64> {
    let mut set = vec![0; n.div_ceil(64)];
    for &i in support {
        set[i / 64] |= 1 << (i % 64);
    }
    set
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
        let support: Vec<usize> = (0..axis.len()).filter(|&i| axis[i] != 0.0).collect();
        self.mask.push(
            axis.iter()
                .all(|v| v.is_finite())
                .then(|| bit_set(&support, axis.len())),
        );
        self.support.push(support);
        self.axes.push(axis);
        true
    }

    pub fn rank(&self) -> usize {
        self.axes.len()
    }

    /// The basis of the first `rows` rows this one was built from: Gram–Schmidt takes the
    /// rows in order, so it is the state it had after them — the axes selected among them.
    fn prefix(&self, rows: usize) -> Self {
        let k = self.selected.iter().take_while(|&&i| i < rows).count();
        Self {
            axes: self.axes[..k].to_vec(),
            support: self.support[..k].to_vec(),
            mask: self.mask[..k].to_vec(),
            selected: self.selected[..k].to_vec(),
        }
    }

    /// This basis (of `rows[..from]`) grown by `rows[from..]`, as [`Self::new`] would.
    fn extended(mut self, rows: &[&[f64]], from: usize) -> Self {
        for (i, row) in rows.iter().enumerate().skip(from) {
            if self.add(row) {
                self.selected.push(i);
            }
        }
        self
    }

    /// Subtract every axis's component, twice. A finite axis whose support holds only zeros
    /// of `x` is skipped: its sum `Σ x[i]·axis[i]` is a signed zero and adding `±0·axis[i]`
    /// to a `+0` entry leaves `+0` — unchanged, bit for bit, as long as `x` holds no `-0`.
    /// It never gets one (a sum is `-0` only of two `-0`s), so a vector that starts
    /// without one is projected on the axes it meets alone; one that does not takes every
    /// axis. Which entries may be nonzero is tracked as a bit set (a superset: an entry an
    /// update leaves zero stays in it, which only computes a skippable axis).
    pub fn project(&self, x: &mut [f64]) {
        let negative_zero = x.iter().any(|v| v.to_bits() == (-0.0_f64).to_bits());
        let mut nonzero = {
            let support: Vec<usize> = (0..x.len()).filter(|&i| x[i] != 0.0).collect();
            bit_set(&support, x.len())
        };
        // Reorthogonalize to avoid artificially independent redundant rows.
        for _ in 0..2 {
            for ((axis, support), mask) in self.axes.iter().zip(&self.support).zip(&self.mask) {
                if let Some(mask) = mask {
                    if !negative_zero && !mask.iter().zip(&nonzero).any(|(a, b)| a & b != 0) {
                        continue;
                    }
                }
                let scale = -sparse_dot(x, axis, support);
                for &i in support {
                    x[i] += scale * axis[i];
                    if x[i] != 0.0 {
                        nonzero[i / 64] |= 1 << (i % 64);
                    }
                }
            }
        }
    }

    pub fn null(&self, n: usize) -> Vec<Vec<f64>> {
        let mut basis = Self {
            axes: self.axes.clone(),
            support: self.support.clone(),
            mask: self.mask.clone(),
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

    /// Whether two bases are the same, bit for bit.
    pub fn same_bits(&self, other: &Self) -> bool {
        let bits = |axes: &[Vec<f64>]| -> Vec<Vec<u64>> {
            axes.iter()
                .map(|a| a.iter().map(|v| v.to_bits()).collect())
                .collect()
        };
        bits(&self.axes) == bits(&other.axes)
            && self.support == other.support
            && self.mask == other.mask
            && self.selected == other.selected
    }

    /// Whether row `i` (of the `rows` this basis was built from) is independent of all the
    /// others: the basis of the rows without it has a lower rank. That basis takes the
    /// rows before `i` exactly as this one did, so it starts from this one's prefix.
    pub fn unique(&self, rows: &[&[f64]], i: usize) -> bool {
        if !self.selected.contains(&i) {
            return false;
        }
        let mut without = self.prefix(i);
        for row in rows.iter().skip(i + 1) {
            without.add(row);
        }
        debug_assert_eq!(
            without.rank(),
            Self::new(
                &rows
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != i)
                    .map(|(_, row)| *row)
                    .collect::<Vec<_>>(),
            )
            .rank(),
            "the basis without a row differs"
        );
        without.rank() < self.rank()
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The projection before its exact skips: every axis, every time, and a `hypot` per
    /// entry — the reference the fast [`Basis`] must reproduce bit for bit.
    #[derive(Default)]
    struct Reference {
        axes: Vec<Vec<f64>>,
        support: Vec<Vec<usize>>,
        selected: Vec<usize>,
    }

    fn dense_norm(a: &[f64]) -> f64 {
        a.iter().fold(0.0_f64, |m, v| m.hypot(*v))
    }

    impl Reference {
        fn new(rows: &[&[f64]]) -> Self {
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
            for _ in 0..2 {
                for (axis, support) in self.axes.iter().zip(&self.support) {
                    let scale = -sparse_dot(&free, axis, support);
                    for &i in support {
                        free[i] += scale * axis[i];
                    }
                }
            }
            let length = dense_norm(&free);
            if length <= RANK_TOL * dense_norm(row).max(1.0) {
                return false;
            }
            let axis: Vec<f64> = free.into_iter().map(|x| x / length).collect();
            self.support
                .push((0..axis.len()).filter(|&i| axis[i] != 0.0).collect());
            self.axes.push(axis);
            true
        }

        fn null(&self, n: usize) -> Vec<Vec<f64>> {
            let mut basis = Self {
                axes: self.axes.clone(),
                support: self.support.clone(),
                selected: Vec::new(),
            };
            for i in 0..n {
                let axis: Vec<_> = (0..n).map(|j| f64::from(i == j)).collect();
                basis.add(&axis);
            }
            basis.axes.into_iter().skip(self.axes.len()).collect()
        }
    }

    fn bits(v: &[Vec<f64>]) -> Vec<Vec<u64>> {
        v.iter()
            .map(|r| r.iter().map(|x| x.to_bits()).collect())
            .collect()
    }

    /// Sparse rows in loop-like blocks: a few nonzeros near a block's coordinates, repeated
    /// and combined rows (rank deficiency), negative zeros, an occasional dense row and an
    /// occasional NaN or infinity.
    fn matrix(seed: u64, m: usize, n: usize) -> Vec<Vec<f64>> {
        let mut s = seed | 1;
        let mut next = move || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            s
        };
        let mut rows: Vec<Vec<f64>> = Vec::new();
        for r in 0..m {
            let mut row = vec![0.0; n];
            match next() % 23 {
                0 if r > 1 => {
                    let a = (next() % r as u64) as usize;
                    let b = (next() % r as u64) as usize;
                    for i in 0..n {
                        row[i] = rows[a][i] - 0.5 * rows[b][i];
                    }
                }
                1 if r > 0 => row = rows[(next() % r as u64) as usize].clone(),
                2 => row
                    .iter_mut()
                    .for_each(|v| *v = (next() % 1000) as f64 / 7.0 - 70.0),
                _ => {
                    let block = (next() % (n as u64 / 8).max(1)) as usize * 8;
                    for _ in 0..1 + next() % 5 {
                        let i = (block + (next() % 12) as usize).min(n - 1);
                        row[i] = f64::from_bits(0x3ff0_0000_0000_0000 | (next() >> 12))
                            * if next() % 2 == 0 { 1.0 } else { -1e-3 };
                    }
                }
            }
            match next() % 41 {
                0 => row[(next() % n as u64) as usize] = -0.0,
                1 if seed.is_multiple_of(3) => row[(next() % n as u64) as usize] = f64::NAN,
                2 if seed.is_multiple_of(5) => row[(next() % n as u64) as usize] = f64::INFINITY,
                _ => {}
            }
            rows.push(row);
        }
        rows
    }

    #[test]
    fn basis_skips_are_bit_identical_to_the_dense_projection() {
        for seed in 1..60_u64 {
            let (m, n) = (5 + (seed as usize * 7) % 90, 3 + (seed as usize * 13) % 70);
            let rows = matrix(seed, m, n);
            let rows: Vec<&[f64]> = rows.iter().map(Vec::as_slice).collect();
            let fast = Basis::new(&rows);
            let reference = Reference::new(&rows);
            assert_eq!(bits(&fast.axes), bits(&reference.axes), "seed {seed}");
            assert_eq!(fast.support, reference.support, "seed {seed}");
            assert_eq!(fast.selected, reference.selected, "seed {seed}");
            assert_eq!(bits(&fast.null(n)), bits(&reference.null(n)), "seed {seed}");
            for row in &rows {
                assert_eq!(
                    norm(row).to_bits(),
                    dense_norm(row).to_bits(),
                    "seed {seed}"
                );
            }
        }
    }

    // Value: protects=a basis grown from the equality basis's prefix (`basis_of`, `prefix`,
    // `extended`, `unique`) is the basis Gram–Schmidt builds from scratch, bit for bit, and
    // so is every rank, null space and independence verdict read from it; fails_when=the
    // prefix keeps an axis selected at or after its cut, the growth numbers its rows from 0,
    // or `unique` drops a row the basis needs; why_new=the prefix sharing is new; seam=none;
    // no_claim=the projection itself (the test above)
    #[test]
    fn grown_bases_are_bit_identical_to_fresh_ones() {
        for seed in 1..40_u64 {
            let (m, n) = (5 + (seed as usize * 7) % 60, 3 + (seed as usize * 13) % 50);
            let mut d = Linearization::new(n, 0, 0, 0);
            d.equality = matrix(seed, m, n);
            let extra = matrix(seed + 1000, 1 + seed as usize % 9, n);
            let equality: Vec<&[f64]> = d.equality.iter().map(Vec::as_slice).collect();
            for common in [0, 1, m / 2, m] {
                // The first `common` equality rows, then rows of other constraints.
                let rows: Vec<&[f64]> = equality[..common]
                    .iter()
                    .copied()
                    .chain(extra.iter().map(Vec::as_slice))
                    .collect();
                let fresh = Basis::new(&rows);
                let grown = d.basis_of(&rows, common);
                assert!(grown.same_bits(&fresh), "seed {seed}, common {common}");
                assert_eq!(bits(&grown.null(n)), bits(&fresh.null(n)), "seed {seed}");
                let reference = Reference::new(&rows);
                assert_eq!(bits(&grown.axes), bits(&reference.axes), "seed {seed}");
            }
            // Exactly the equality rows: the equality basis itself.
            let fresh = Basis::new(&equality);
            assert!(d.basis_of(&equality, m).same_bits(&fresh), "seed {seed}");
            for i in 0..m {
                let without: Vec<&[f64]> =
                    (0..m).filter(|&j| j != i).map(|j| equality[j]).collect();
                let want = fresh.selected.contains(&i)
                    && Reference::new(&without).axes.len() < fresh.rank();
                assert_eq!(fresh.unique(&equality, i), want, "seed {seed}, row {i}");
            }
        }
    }
}
