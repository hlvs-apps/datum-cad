// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! FEmTool (ModelingData/TKGeomBase/FEmTool): the profile matrix, the assembly of a linear system with constraints,
//! curves made of elements in a Hermite and Jacobi basis, and the three criteria of smoothness.

use std::rc::Rc;
use std::sync::OnceLock;

use occt_bspl::plib;
use occt_geom::Shape;
use occt_math::integration::{gauss_points, gauss_points_max, gauss_weights, GaussSetIntegration};
use occt_math::{FunctionSet, IntegerVector, Vector};

use crate::error::{Error, Result};
use crate::plib_hermit_jacobi::HermitJacobi;

/// The global variables of an element, for each dimension and element. Variables are numbered from 1.
pub type AssemblyTable = Vec<Vec<Vec<usize>>>;

/// FEmTool_ProfileMatrix: a symmetric matrix of which each row is kept from its first element that is not null.
/// Rows and columns are numbered from 1.
#[derive(Clone, Debug)]
struct ProfileMatrix {
    /// For each row how many elements there are before the diagonal, and where the diagonal lies.
    width: Vec<usize>,
    diag: Vec<usize>,
    /// The next row that has an element in the same column, 0 for none.
    next: Vec<usize>,
    matrix: Vec<f64>,
    decomposed: Vec<f64>,
    is_decomposed: bool,
}

impl ProfileMatrix {
    /// `first`: the first column of each row, from index 1.
    fn new(first: &[usize]) -> Self {
        let n = first.len() - 1;
        let (mut width, mut diag) = (vec![0; n + 1], vec![0; n + 1]);
        diag[1] = 1;
        for i in 2..=n {
            width[i] = i - first[i];
            diag[i] = diag[i - 1] + width[i] + 1;
        }
        let mut next = vec![0; diag[n] + 1];
        let mut k = 1;
        for i in 1..=n {
            for j in first[i]..=i {
                next[k] = (i + 1..=n).find(|&l| j >= first[l]).unwrap_or(0);
                k += 1;
            }
        }
        let len = diag[n] + 1;
        ProfileMatrix { width, diag, next, matrix: vec![0.; len], decomposed: vec![0.; len], is_decomposed: false }
    }

    fn rows(&self) -> usize {
        self.width.len() - 1
    }

    fn init(&mut self) {
        self.matrix.fill(0.);
        self.is_decomposed = false;
    }

    fn is_in_profile(&self, i: usize, j: usize) -> bool {
        i.abs_diff(j) <= self.width[i.max(j)]
    }

    fn at(&mut self, i: usize, j: usize) -> &mut f64 {
        &mut self.matrix[self.diag[i.max(j)] - i.abs_diff(j)]
    }

    /// Decompose: Cholesky's method. False when the matrix is not positive definite.
    fn decompose(&mut self) -> bool {
        const EPS: f64 = 1.0e-32;
        self.decomposed.fill(0.);
        self.is_decomposed = false;
        let s = &mut self.decomposed;
        for j in 1..self.width.len() {
            let diag = self.diag[j];
            let kj = j - self.width[j];
            let mut sum = 0.;
            for k in diag - self.width[j]..diag {
                sum += s[k] * s[k];
            }
            let a = self.matrix[diag] - sum;
            if a < EPS {
                return false;
            }
            let a = a.sqrt();
            s[diag] = a;
            let mut at = diag;
            loop {
                let i = self.next[at];
                if i == 0 {
                    break;
                }
                at = self.diag[i] - (i - j);
                let kmin = (i - self.width[i]).max(kj);
                let (ik, jk) = (self.diag[i] - i, diag - j);
                let mut sum = 0.;
                for k in kmin..j {
                    sum += s[ik + k] * s[jk + k];
                }
                s[at] = (self.matrix[at] - sum) / a;
            }
        }
        self.is_decomposed = true;
        true
    }

    /// Solve(B, X); all vectors begin at index 1.
    fn solve(&self, b: &[f64]) -> Result<Vec<f64>> {
        if !self.is_decomposed {
            return Err(Error::NotDone("FEmTool_ProfileMatrix::Solve"));
        }
        let s = &self.decomposed;
        let n = self.rows();
        let mut x = vec![0.; n + 1];
        for i in 1..=n {
            let diag = self.diag[i];
            let mut sum = 0.;
            for j in i - self.width[i]..i {
                sum += s[diag - (i - j)] * x[j];
            }
            x[i] = (b[i] - sum) / s[diag];
        }
        for i in (1..=n).rev() {
            let diag = self.diag[i];
            let mut j = self.next[diag];
            let mut sum = 0.;
            while j > 0 {
                let at = self.diag[j] - (j - i);
                sum += s[at] * x[j];
                j = self.next[at];
            }
            x[i] = (x[i] - sum) / s[diag];
        }
        Ok(x)
    }
}

/// Some coefficients of a constraint that follow each other, from the variable `lower` on.
#[derive(Clone, Debug)]
struct Segment {
    lower: usize,
    values: Vec<f64>,
}

impl Segment {
    fn zero(lower: usize, upper: usize) -> Self {
        Segment { lower, values: vec![0.; upper + 1 - lower] }
    }
    fn upper(&self) -> usize {
        self.lower + self.values.len() - 1
    }
    fn iter(&self) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.values.iter().enumerate().map(|(k, &v)| (self.lower + k, v))
    }
    /// The same coefficients in a longer range.
    fn within(&self, lower: usize, upper: usize) -> Self {
        let mut s = Self::zero(lower, upper);
        s.values[self.lower - lower..][..self.values.len()].copy_from_slice(&self.values);
        s
    }
}

/// FEmTool_Assembly: the system H x = B under the constraints G x = C. No dimension depends on another one.
#[derive(Clone, Debug)]
pub struct Assembly {
    table: Rc<AssemblyTable>,
    is_solved: bool,
    h: ProfileMatrix,
    b: Vec<f64>,
    ghgt: Option<ProfileMatrix>,
    /// The rows of G and the values of C, from 0.
    g: Vec<Vec<Segment>>,
    c: Vec<f64>,
}

impl Assembly {
    pub fn new(table: AssemblyTable) -> Self {
        let elements = || table.iter().flatten();
        let n = elements().flatten().copied().max().unwrap_or(1);
        let mut first = vec![n; n + 1];
        for t in elements() {
            let min = t.iter().copied().min().unwrap_or(n);
            for &i in t {
                first[i] = first[i].min(min);
            }
        }
        Assembly { is_solved: false, h: ProfileMatrix::new(&first), b: vec![0.; n + 1], ghgt: None, g: Vec::new(), c: Vec::new(), table: Rc::new(table) }
    }

    pub fn nb_glob_var(&self) -> usize {
        self.b.len() - 1
    }

    pub fn assembly_table(&self) -> Rc<AssemblyTable> {
        self.table.clone()
    }

    pub fn nullify_matrix(&mut self) {
        self.h.init();
        self.is_solved = false;
    }

    pub fn nullify_vector(&mut self) {
        self.b.fill(0.);
    }

    pub fn nullify_constraint(&mut self) {
        self.c.fill(0.);
        self.g.iter_mut().flatten().for_each(|s| s.values.fill(0.));
    }

    /// AddMatrix(Element, Dimension, Dimension, Mat): `mat` holds rows of `n` numbers. Elements and dimensions count
    /// from 0.
    pub fn add_matrix(&mut self, element: usize, dimension: usize, mat: &[f64], n: usize) {
        let t = &self.table[dimension][element];
        for i in 0..t.len().min(n) {
            for j in 0..=i {
                *self.h.at(t[i], t[j]) += mat[i * n + j];
            }
        }
        self.is_solved = false;
    }

    pub fn add_vector(&mut self, element: usize, dimension: usize, v: &[f64]) {
        for (&i, x) in self.table[dimension][element].iter().zip(v) {
            self.b[i] += x;
        }
    }

    pub fn solve(&mut self) -> Result<bool> {
        self.is_solved = self.h.decompose();
        if self.g.is_empty() || !self.is_solved {
            return Ok(self.is_solved);
        }
        let nb = self.g.len();
        if self.ghgt.as_ref().is_none_or(|m| m.rows() != nb) {
            self.ghgt = Some(ProfileMatrix::new(&self.constraint_profile()));
        }
        let Some(m) = &mut self.ghgt else {
            return Err(Error::NullObject("FEmTool_Assembly::Solve"));
        };
        m.init();
        for i in 0..nb {
            let mut gi = vec![0.; self.b.len()];
            for (j, a) in self.g[i].iter().flat_map(Segment::iter) {
                gi[j] = a;
            }
            let qi = self.h.solve(&gi)?;
            for k in i..nb {
                if m.is_in_profile(k + 1, i + 1) {
                    let mut sum = 0.;
                    for (j, a) in self.g[k].iter().flat_map(Segment::iter) {
                        sum += qi[j] * a;
                    }
                    *m.at(k + 1, i + 1) = sum;
                }
            }
        }
        self.is_solved = m.decompose();
        Ok(self.is_solved)
    }

    /// The first constraint that each one has to do with: whose variables lie in the same block of H.
    fn constraint_profile(&self) -> Vec<usize> {
        let n = self.nb_glob_var();
        let mut h1 = vec![true; (n + 1) * (n + 1)];
        let mut block_beg = 1;
        let mut i = 2;
        while i <= n {
            let block_end = i - 1;
            if !self.h.is_in_profile(i, block_end) {
                match (i + 1..=n).find(|&j| self.h.is_in_profile(j, block_end)) {
                    None => {
                        for j in i..=n {
                            for k in block_beg..=block_end {
                                h1[j * (n + 1) + k] = false;
                                h1[k * (n + 1) + j] = false;
                            }
                        }
                        block_beg = block_end + 1;
                    }
                    Some(j) => i = j,
                }
            }
            i += 1;
        }
        let nb = self.g.len();
        let mut first = vec![nb; nb + 1];
        let variables = |g: &[Segment]| g.iter().flat_map(|s| s.lower..=s.upper()).collect::<Vec<_>>();
        let all: Vec<Vec<usize>> = self.g.iter().map(|g| variables(g)).collect();
        for i in 1..=nb {
            let together = |j: &usize| all[i - 1].iter().any(|&k| all[j - 1].iter().any(|&l| h1[k * (n + 1) + l]));
            if let Some(j) = (1..=i).find(together) {
                first[i] = j;
            }
        }
        first
    }

    /// The solution, from index 1.
    pub fn solution(&self) -> Result<Vec<f64>> {
        if !self.is_solved {
            return Err(Error::NotDone("FEmTool_Assembly::Solution"));
        }
        let Some(m) = self.ghgt.as_ref().filter(|_| !self.g.is_empty()) else {
            return self.h.solve(&self.b);
        };
        let v1 = self.h.solve(&self.b)?;
        let mut v2 = vec![0.];
        for (g, c) in self.g.iter().zip(&self.c) {
            let mut sum = 0.;
            for (j, a) in g.iter().flat_map(Segment::iter) {
                sum += v1[j] * a;
            }
            v2.push(sum - c);
        }
        let l = m.solve(&v2)?;
        let mut v1 = self.b.clone();
        for (g, l) in self.g.iter().zip(&l[1..]) {
            for (j, a) in g.iter().flat_map(Segment::iter) {
                v1[j] -= l * a;
            }
        }
        self.h.solve(&v1)
    }

    /// AddConstraint. The constraint counts from 1 as in OCCT, element and dimension from 0.
    pub fn add_constraint(&mut self, index: usize, element: usize, dimension: usize, linear_form: &[f64], value: f64) {
        while self.g.len() < index {
            self.g.push(Vec::new());
            self.c.push(0.);
        }
        let l = &mut self.g[index - 1];
        let indexes = &self.table[dimension][element];
        let min = indexes.iter().copied().min().unwrap_or(1);
        let max = indexes.iter().copied().max().unwrap_or(1);
        // The last segment that begins before the new one, and one that ends behind it.
        let (mut before, mut behind) = (None, None);
        let mut inside = false;
        for (i, s) in l.iter().enumerate() {
            if min >= s.lower {
                before = Some(i);
                if max <= s.upper() {
                    behind = before;
                    inside = true;
                    break;
                }
            }
            if max <= s.upper() {
                behind = Some(i);
            }
        }
        let at = match (before, behind) {
            (Some(i), _) if inside => i,
            (None, None) => {
                l.push(Segment::zero(min, max));
                l.len() - 1
            }
            (None, Some(k)) => {
                if max < l[k].lower {
                    l.insert(0, Segment::zero(min, max));
                } else {
                    l[0] = l[k].within(min, l[k].upper());
                }
                0
            }
            (Some(k), None) => {
                if min > l[k].upper() {
                    l.push(Segment::zero(min, max));
                } else {
                    let last = l.len() - 1;
                    l[last] = l[k].within(l[k].lower, max);
                }
                l.len() - 1
            }
            (Some(a), Some(b)) => match (min <= l[a].upper(), max >= l[b].lower) {
                (true, false) => {
                    l[a] = l[a].within(l[a].lower, max);
                    a
                }
                (false, true) => {
                    l[b] = l[b].within(min, l[b].upper());
                    b
                }
                (false, false) => {
                    l.insert(a + 1, Segment::zero(min, max));
                    a + 1
                }
                (true, true) => {
                    let mut s = l[a].within(l[a].lower, l[b].upper());
                    let from = l[b].lower - s.lower;
                    s.values[from..].copy_from_slice(&l[b].values);
                    l[a] = s;
                    l.remove(a + 1);
                    a
                }
            },
        };
        let s = &mut l[at];
        for (&i, x) in indexes.iter().zip(linear_form) {
            s.values[i - s.lower] += x;
        }
        self.c[index - 1] += value;
    }
}

/// PLib::EvalLength(Degree, Dimension, PolynomialCoeff, U1, U2, Length)
fn eval_length(degree: usize, dimension: usize, poly: &[f64], u1: f64, u2: f64) -> f64 {
    let nb = 4 * (degree / 4 + 1).min(10) as i32;
    let (mut points, mut weights) = (Vector::new(1, nb), Vector::new(1, nb));
    gauss_points(nb, &mut points);
    gauss_weights(nb, &mut weights);
    let c1 = (u2 + u1) / 2.;
    let c2 = (u2 - u1) / 2.;
    let mut sum = 0.;
    for j in 1..=nb / 2 {
        let tran = c2 * points.value(j);
        let (x1, x2) = (c1 + tran, c1 - tran);
        let (mut der1, mut der2) = (0., 0.);
        for idim in 0..dimension {
            let mut d1 = degree as f64 * poly[idim + degree * dimension];
            let mut d2 = d1;
            for i in (1..degree).rev() {
                let dd = i as f64 * poly[idim + i * dimension];
                d1 = d1 * x1 + dd;
                d2 = d2 * x2 + dd;
            }
            der1 += d1 * d1;
            der2 += d2 * d2;
        }
        sum += weights.value(j) * c2 * (der1.sqrt() + der2.sqrt());
    }
    sum
}

/// What is known of an element: the polynomial, its first and its second derivative.
#[derive(Clone, Copy, Debug, Default)]
struct Known {
    poly: bool,
    deri: bool,
    secn: bool,
}

/// The element that was asked last.
#[derive(Clone, Copy, Debug)]
struct Span {
    index: usize,
    uf: f64,
    ul: f64,
    denom: f64,
    sum: f64,
}

/// FEmTool_Curve: `nb_elements` polynomials between the knots. Elements count from 0.
#[derive(Clone, Debug)]
pub struct Curve {
    dimension: usize,
    base: Rc<HermitJacobi>,
    pub knots: Vec<f64>,
    degree: Vec<usize>,
    coeff: Vec<f64>,
    poly: Vec<f64>,
    deri: Vec<f64>,
    secn: Vec<f64>,
    known: Vec<Known>,
    /// The length of each element.
    length: Vec<Option<f64>>,
    span: Option<Span>,
}

impl Curve {
    pub fn new(dimension: usize, nb_elements: usize, base: Rc<HermitJacobi>) -> Self {
        let deg = base.work_degree() as usize;
        let size = dimension * nb_elements;
        Curve {
            dimension,
            base,
            knots: vec![0.; nb_elements + 1],
            degree: vec![deg; nb_elements],
            coeff: vec![0.; size * (deg + 1)],
            poly: vec![0.; size * (deg + 1)],
            deri: vec![0.; size * deg],
            secn: vec![0.; size * deg.saturating_sub(1)],
            known: vec![Known::default(); nb_elements],
            length: vec![None; nb_elements],
            span: None,
        }
    }

    pub fn nb_elements(&self) -> usize {
        self.degree.len()
    }
    pub fn dimension(&self) -> usize {
        self.dimension
    }
    pub fn base(&self) -> &Rc<HermitJacobi> {
        &self.base
    }
    pub fn work_degree(&self) -> usize {
        self.base.work_degree() as usize
    }
    pub fn degree(&self, element: usize) -> usize {
        self.degree[element]
    }

    /// Where the coefficients of an element begin.
    fn start(&self, element: usize) -> usize {
        element * (self.work_degree() + 1) * self.dimension
    }

    fn forget(&mut self, element: usize) {
        self.known[element] = Known::default();
        self.length[element] = None;
    }

    /// SetElement: `coeffs` holds a row for each function of the basis, with all dimensions.
    pub fn set_element(&mut self, element: usize, coeffs: &[f64]) {
        let dim = self.dimension;
        let base = self.start(element);
        let n = (self.degree[element] + 1) * dim;
        self.coeff[base..base + n].copy_from_slice(&coeffs[..n]);
        let half = (self.knots[element + 1] - self.knots[element]) / 2.;
        let niv = self.base.niv_constr() as usize;
        for i in 1..=niv {
            let mfact = half.powf(i as f64);
            for j in 0..dim {
                self.coeff[base + i * dim + j] *= mfact;
                self.coeff[base + (niv + 1 + i) * dim + j] *= mfact;
            }
        }
        self.forget(element);
    }

    pub fn element(&self, element: usize) -> Vec<f64> {
        let dim = self.dimension;
        let base = self.start(element);
        let mut coeffs = self.coeff[base..base + (self.degree[element] + 1) * dim].to_vec();
        let stenor = 2. / (self.knots[element + 1] - self.knots[element]);
        let niv = self.base.niv_constr() as usize;
        for i in 1..=niv {
            let mfact = stenor.powf(i as f64);
            for j in 0..dim {
                coeffs[i * dim + j] *= mfact;
                coeffs[(niv + 1 + i) * dim + j] *= mfact;
            }
        }
        coeffs
    }

    /// GetPolynom: the coefficients of the powers, for each element as many as the highest degree needs.
    pub fn polynom(&mut self) -> &[f64] {
        for i in 0..self.nb_elements() {
            self.update(i, 0);
        }
        &self.poly
    }

    fn locate(&mut self, u: f64) -> Span {
        if let Some(s) = self.span {
            if !(u < s.uf || u > s.ul || self.knots[s.index] != s.uf || self.knots[s.index + 1] != s.ul) {
                return s;
            }
        }
        let k = &self.knots;
        let n = self.nb_elements();
        let index = if u <= k[1] { 0 } else { (1..n).find(|&i| u >= k[i] && u <= k[i + 1]).unwrap_or(n - 1) };
        let (uf, ul) = (k[index], k[index + 1]);
        let s = Span { index, uf, ul, denom: 1. / (ul - uf), sum: uf + ul };
        self.span = Some(s);
        s
    }

    fn eval(&self, u: f64, s: &Span, degree: usize, coeffs: &[f64], out: &mut [f64]) {
        let u = (2. * u - s.sum) * s.denom;
        let dim = self.dimension as i32;
        plib::no_derivative_eval_polynomial(u, degree as i32, dim, degree as i32 * dim, coeffs, out);
    }

    pub fn d0(&mut self, u: f64, out: &mut [f64]) {
        let s = self.locate(u);
        self.update(s.index, 0);
        self.eval(u, &s, self.degree[s.index], &self.poly[self.start(s.index)..], out);
    }

    /// The first derivative.
    pub fn d1(&mut self, u: f64, out: &mut [f64]) {
        let s = self.locate(u);
        self.update(s.index, 1);
        self.eval(u, &s, self.degree[s.index] - 1, &self.deri[s.index * self.work_degree() * self.dimension..], out);
        let f = 2. * s.denom;
        out.iter_mut().for_each(|x| *x *= f);
    }

    /// The second derivative.
    pub fn d2(&mut self, u: f64, out: &mut [f64]) {
        let s = self.locate(u);
        if self.degree[s.index] < 2 {
            // OCCT reads before the coefficients here.
            return out.fill(0.);
        }
        self.update(s.index, 2);
        self.eval(u, &s, self.degree[s.index] - 2, &self.secn[s.index * (self.work_degree() - 1) * self.dimension..], out);
        let f = 4. * s.denom * s.denom;
        out.iter_mut().for_each(|x| *x *= f);
    }

    fn length_within(&mut self, element: usize, from: f64, to: f64) -> f64 {
        self.update(element, 0);
        eval_length(self.degree[element], self.dimension, &self.poly[self.start(element)..], from, to)
    }

    fn whole_length(&mut self, element: usize) -> f64 {
        self.length[element].unwrap_or_else(|| {
            let l = self.length_within(element, -1., 1.);
            self.length[element] = Some(l);
            l
        })
    }

    /// Length(FirstU, LastU)
    pub fn length(&mut self, first: f64, last: f64) -> Result<f64> {
        if first > last {
            return Err(Error::OutOfRange("FEmTool_Curve::Length"));
        }
        let n = self.nb_elements();
        let k = &self.knots;
        let find = |from: usize, u: f64| if k[0] > u { 0 } else { (from..n).find(|&i| u >= k[i] && u <= k[i + 1]).unwrap_or(n - 1) };
        let low = find(0, first);
        let mut high = find(low, last);
        if k[n] < last {
            high = n - 1;
        }
        let local = |u: f64, i: usize| (2. * u - k[i] - k[i + 1]) / (k[i + 1] - k[i]);
        let (first_s, last_s) = (local(first, low), local(last, high));
        if low == high {
            return Ok(self.length_within(low, first_s, last_s));
        }
        let mut length = 0.;
        if first_s < -1. {
            length += self.length_within(low, first_s, -1.);
            length += self.whole_length(low);
        } else {
            length += self.length_within(low, first_s, 1.);
        }
        if last_s > 1. {
            length += self.length_within(high, 1., last_s);
            length += self.whole_length(high);
        } else {
            length += self.length_within(high, -1., last_s);
        }
        for i in low + 1..high {
            length += self.whole_length(i);
        }
        Ok(length)
    }

    pub fn set_degree(&mut self, element: usize, degree: usize) -> Result<()> {
        if degree > self.work_degree() {
            return Err(Error::OutOfRange("FEmTool_Curve::SetDegree"));
        }
        self.degree[element] = degree;
        self.forget(element);
        Ok(())
    }

    /// ReduceDegree: a lower degree for the element where that changes it by no more than `tol`.
    pub fn reduce_degree(&mut self, element: usize, tol: f64) {
        let deg = self.degree[element];
        let (new, _) = self.base.reduce_degree(self.dimension as i32, deg as i32, tol, &self.coeff[self.start(element)..]);
        let new = new.max(2 * self.base.niv_constr() + 1) as usize;
        if new < deg {
            self.degree[element] = new;
            self.forget(element);
        }
    }

    fn update(&mut self, element: usize, order: i32) {
        let (dim, deg, work) = (self.dimension, self.degree[element], self.work_degree());
        let start = self.start(element);
        if !self.known[element].poly {
            let n = dim * (deg + 1);
            self.base.to_coefficients(dim as i32, deg as i32, &self.coeff[start..start + n], &mut self.poly[start..start + n]);
            self.known[element].poly = true;
        }
        if order >= 1 && !self.known[element].deri {
            let to = element * work * dim;
            for i in 1..=deg {
                for j in 0..dim {
                    self.deri[to + (i - 1) * dim + j] = i as f64 * self.poly[start + i * dim + j];
                }
            }
            self.known[element].deri = true;
        }
        if order >= 2 && !self.known[element].secn {
            let (from, to) = (element * work * dim, element * (work - 1) * dim);
            for i in 1..deg {
                for j in 0..dim {
                    self.secn[to + (i - 1) * dim + j] = i as f64 * self.deri[from + i * dim + j];
                }
            }
            self.known[element].secn = true;
        }
    }
}

/// FEmTool_LinearTension, _LinearFlexion and _LinearJerk: the integral of the square of the first, second or third
/// derivative over an element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Tension,
    Flexion,
    Jerk,
}

/// The degree of the basis for which the reference matrices are made.
const REF_DEGREE: usize = 14;

/// FEmTool_ElementsOfRefMatrix: the products of the derivatives of all pairs of functions of the basis.
struct ElementsOfRefMatrix {
    base: HermitJacobi,
    order: i32,
}

impl FunctionSet for ElementsOfRefMatrix {
    fn nb_variables(&self) -> i32 {
        1
    }
    fn nb_equations(&self) -> i32 {
        ((REF_DEGREE + 2) * (REF_DEGREE + 1) / 2) as i32
    }
    fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
        let mut b = [[0.; REF_DEGREE + 1]; 4];
        let [b0, b1, b2, b3] = &mut b;
        if self.base.d0123(self.order, x.value(x.lower()), b0, b1, b2, b3).is_err() {
            return false;
        }
        let b = &b[self.order as usize];
        let pairs = (0..=REF_DEGREE).flat_map(|i| (i..=REF_DEGREE).map(move |j| (i, j)));
        for (to, (i, j)) in f.as_mut_slice().iter_mut().zip(pairs) {
            *to = b[i] * b[j];
        }
        true
    }
}

type RefMatrix = [[f64; REF_DEGREE + 1]; REF_DEGREE + 1];

/// The reference matrix of a criterion for a basis that is C0, C1 or C2 at its ends.
fn ref_matrix(kind: Kind, order: i32) -> Result<&'static RefMatrix> {
    static ALL: OnceLock<Result<Vec<RefMatrix>>> = OnceLock::new();
    let make = || -> Result<Vec<RefMatrix>> {
        let mut all = Vec::new();
        for derivative in 1..=3 {
            for shape in [Shape::C0, Shape::C1, Shape::C2] {
                let mut f = ElementsOfRefMatrix { base: HermitJacobi::new(REF_DEGREE as i32, shape)?, order: derivative };
                let points = (4 * ((REF_DEGREE as i32 + 1) / 2 + 1)).min(gauss_points_max());
                let one = |v: f64| Vector::with_value(1, 1, v);
                let g = GaussSetIntegration::new(&mut f, &one(-1.), &one(1.), &IntegerVector::with_value(1, 1, points))?;
                let mut elements = g.value()?.as_slice().iter();
                let mut m = [[0.; REF_DEGREE + 1]; REF_DEGREE + 1];
                for i in 0..=REF_DEGREE {
                    for (j, &e) in (i..=REF_DEGREE).zip(elements.by_ref()) {
                        m[i][j] = e;
                        m[j][i] = e;
                    }
                }
                all.push(m);
            }
        }
        Ok(all)
    };
    match ALL.get_or_init(make) {
        Ok(all) => all.get(kind as usize * 3 + order as usize).ok_or(Error::Construction("FEmTool_ElementaryCriterion")),
        Err(e) => Err(*e),
    }
}

#[derive(Clone, Debug)]
pub struct Criterion {
    kind: Kind,
    order: usize,
    degree: usize,
    matrix: &'static RefMatrix,
}

impl Criterion {
    pub fn new(kind: Kind, degree: usize, order: i32) -> Result<Self> {
        if degree > REF_DEGREE {
            return Err(Error::Construction("Degree too high"));
        }
        Ok(Criterion { kind, order: order as usize, degree, matrix: ref_matrix(kind, order)? })
    }

    /// The power of half the length of the element that belongs to a function of the basis at its ends.
    fn power(&self, i: usize) -> f64 {
        (if i <= self.order { i } else { i - self.order - 1 }) as f64
    }

    fn scale(&self, half: f64) -> f64 {
        match self.kind {
            Kind::Tension => 2. / half,
            Kind::Flexion => 2. / half.powf(3.),
            Kind::Jerk => 2. / half.powf(5.),
        }
    }

    /// Value() for the coefficients of an element between two knots.
    pub fn value(&self, coeffs: &[f64], dimension: usize, first: f64, last: f64) -> f64 {
        let deg = (coeffs.len() / dimension - 1).min(self.degree);
        let deg_h = (2 * self.order + 1).min(deg);
        let half = (last - first) / 2.;
        let mut new = coeffs[..(deg + 1) * dimension].to_vec();
        for i in 0..=deg_h {
            let mfact = half.powf(self.power(i));
            new[i * dimension..][..dimension].iter_mut().for_each(|x| *x *= mfact);
        }
        let mut sum = 0.;
        for dim in 0..dimension {
            let c = |i: usize| new[i * dimension + dim];
            for i in 0..=deg {
                let mut line = 0.5 * self.matrix[i][i] * c(i);
                for j in 0..i {
                    line += self.matrix[i][j] * c(j);
                }
                sum += line * c(i);
                if self.kind == Kind::Jerk && sum < 0. {
                    sum = 0.;
                }
            }
        }
        if self.kind == Kind::Flexion && sum < 0. {
            sum = 0.;
        }
        self.scale(half) * sum
    }

    /// Hessian: `h` holds `n` rows of `n` numbers.
    pub fn hessian(&self, first: f64, last: f64, h: &mut [f64], n: usize) {
        let deg = self.degree.min(n - 1);
        let deg_h = (2 * self.order + 1).min(deg);
        let half = (last - first) / 2.;
        let scale = self.scale(half);
        h.fill(0.);
        for i in 0..=deg {
            let on_ends = i <= deg_h;
            let mfact = if on_ends { half.powf(self.power(i)) * scale } else { scale };
            for j in i..=deg {
                let v = if j <= deg_h { mfact * half.powf(self.power(j)) * self.matrix[i][j] } else { mfact * self.matrix[i][j] };
                h[i * n + j] = v;
                h[j * n + i] = v;
            }
        }
    }
}
