// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The simple constraints of a plate: Plate_PinpointConstraint, Plate_LinearXYZConstraint, Plate_LinearScalarConstraint,
//! Plate_LineConstraint, Plate_PlaneConstraint, Plate_SampledCurveConstraint, Plate_GlobalTranslationConstraint.

use crate::error::{Error, Result};
use occt_gp::{Lin, Pln, XY, XYZ};

/// Plate_PinpointConstraint: the value of a derivative at one point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PinpointConstraint {
    value: XYZ,
    pnt2d: XY,
    idu: i32,
    idv: i32,
}

impl PinpointConstraint {
    /// Plate_PinpointConstraint(point2d, ImposedValue, iu, iv).
    pub fn new(point2d: XY, imposed_value: XYZ, iu: i32, iv: i32) -> Self {
        PinpointConstraint { value: imposed_value, pnt2d: point2d, idu: iu, idv: iv }
    }
    pub fn pnt2d(&self) -> XY {
        self.pnt2d
    }
    pub fn idu(&self) -> i32 {
        self.idu
    }
    pub fn idv(&self) -> i32 {
        self.idv
    }
    pub fn value(&self) -> XYZ {
        self.value
    }
}

impl Default for PinpointConstraint {
    fn default() -> Self {
        PinpointConstraint::new(XY::new(0., 0.), XYZ::new(0., 0., 0.), 0, 0)
    }
}

/// Rows of linear combinations of pinpoint constraints: Plate_LinearXYZConstraint with numbers as coefficients,
/// Plate_LinearScalarConstraint with vectors. The indices of `set_ppc` and `set_coeff` count from 1.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearConstraint<C> {
    ppc: Vec<PinpointConstraint>,
    /// Row by row, one column per pinpoint constraint.
    coef: Vec<C>,
    rows: usize,
}

/// Plate_LinearXYZConstraint: the three coordinates stay independent of each other.
pub type LinearXYZConstraint = LinearConstraint<f64>;
/// Plate_LinearScalarConstraint: combines the coordinates.
pub type LinearScalarConstraint = LinearConstraint<XYZ>;

impl<C: Copy> LinearConstraint<C> {
    /// One row, from an array of coefficients.
    pub fn from_row(ppc: &[PinpointConstraint], coeff: &[C]) -> Result<Self> {
        Self::from_rows(ppc, coeff, 1)
    }

    /// `rows` rows of coefficients, one after the other.
    pub fn from_rows(ppc: &[PinpointConstraint], coeff: &[C], rows: usize) -> Result<Self> {
        if coeff.len() != ppc.len() * rows {
            return Err(Error::Dimension("Plate_LinearConstraint"));
        }
        Ok(LinearConstraint { ppc: ppc.to_vec(), coef: coeff.to_vec(), rows })
    }

    fn with_size(col_len: usize, row_len: usize, zero: C) -> Self {
        LinearConstraint { ppc: vec![PinpointConstraint::default(); row_len], coef: vec![zero; col_len * row_len], rows: col_len }
    }

    /// GetPPC().
    pub fn ppc(&self) -> &[PinpointConstraint] {
        &self.ppc
    }
    /// Coeff().ColLength(): the number of rows.
    pub fn nb_rows(&self) -> usize {
        self.rows
    }
    /// Coeff().RowLength(): the number of columns.
    pub fn nb_cols(&self) -> usize {
        self.ppc.len()
    }
    /// A row of Coeff(), counted from 0.
    pub fn row(&self, row: usize) -> &[C] {
        &self.coef[row * self.ppc.len()..(row + 1) * self.ppc.len()]
    }
    /// SetPPC(Index, Value).
    pub fn set_ppc(&mut self, index: usize, value: PinpointConstraint) -> Result<()> {
        *self.ppc.get_mut(index.wrapping_sub(1)).ok_or(Error::OutOfRange("Plate_LinearConstraint::SetPPC"))? = value;
        Ok(())
    }
    /// SetCoeff(Row, Col, Value).
    pub fn set_coeff(&mut self, row: usize, col: usize, value: C) -> Result<()> {
        if row < 1 || row > self.rows || col < 1 || col > self.ppc.len() {
            return Err(Error::OutOfRange("Plate_LinearConstraint::SetCoeff"));
        }
        self.coef[(row - 1) * self.ppc.len() + col - 1] = value;
        Ok(())
    }
}

impl LinearXYZConstraint {
    /// Plate_LinearXYZConstraint(ColLen, RowLen): all coefficients 0.
    pub fn new(col_len: usize, row_len: usize) -> Self {
        Self::with_size(col_len, row_len, 0.0)
    }
}

impl LinearScalarConstraint {
    /// Plate_LinearScalarConstraint(ColLen, RowLen): all coefficients 0.
    pub fn new(col_len: usize, row_len: usize) -> Self {
        Self::with_size(col_len, row_len, XYZ::new(0., 0., 0.))
    }

    /// Plate_LinearScalarConstraint(PPC1, coeff).
    pub fn single(ppc: PinpointConstraint, coeff: XYZ) -> Self {
        LinearConstraint { ppc: vec![ppc], coef: vec![coeff], rows: 1 }
    }

    /// Plate_LineConstraint(point2d, lin, iu, iv): the point lies on a straight line.
    pub fn line(point2d: XY, lin: &Lin, iu: i32, iv: i32) -> Result<Self> {
        let dir = lin.direction().xyz();
        // Two directions across the line.
        let mut d1 = XYZ::new(1., 0., 0.).crossed(dir);
        let d2 = XYZ::new(0., 1., 0.).crossed(dir);
        if d2.square_modulus() > d1.square_modulus() {
            d1 = d2;
        }
        d1.normalize()?;
        let mut d2 = dir.crossed(d1);
        d2.normalize()?;
        let ppc = PinpointConstraint::new(point2d, lin.location().xyz(), iu, iv);
        Self::from_rows(&[ppc], &[d1, d2], 2)
    }

    /// Plate_PlaneConstraint(point2d, pln, iu, iv): the point lies in a plane.
    pub fn plane(point2d: XY, pln: &Pln, iu: i32, iv: i32) -> Result<Self> {
        let mut dir = pln.axis().direction().xyz();
        dir.normalize()?;
        Ok(Self::single(PinpointConstraint::new(point2d, pln.location().xyz(), iu, iv), dir))
    }
}

/// The B-spline basis function of degree 1.
fn b0(t: f64) -> f64 {
    let s = 1. - if t < 0. { -t } else { t };
    if s < 0. {
        0.
    } else {
        s
    }
}

impl LinearXYZConstraint {
    /// Plate_SampledCurveConstraint(SOPPC, n): m pinpoint constraints driven by n unknowns.
    pub fn sampled_curve(soppc: &[PinpointConstraint], n: usize) -> Result<Self> {
        let m = soppc.len();
        if n > m {
            return Err(Error::Dimension("Plate_SampledCurveConstraint"));
        }
        let ratio = (n + 1) as f64 / (m + 1) as f64;
        let coef: Vec<f64> = (1..=n).flat_map(|i| (1..=m).map(move |j| b0(ratio * j as f64 - i as f64))).collect();
        Self::from_rows(soppc, &coef, n)
    }

    /// Plate_GlobalTranslationConstraint(SOfXY): the points move together, without a change of their distances.
    pub fn global_translation(points: &[XY]) -> Result<Self> {
        let n = points.len();
        if n == 0 {
            return Err(Error::OutOfRange("Plate_GlobalTranslationConstraint"));
        }
        let ppc: Vec<_> = points.iter().map(|p| PinpointConstraint::new(*p, XYZ::new(0., 0., 0.), 0, 0)).collect();
        let mut res = LinearConstraint { ppc, coef: vec![0.0; (n - 1) * n], rows: n - 1 };
        for i in 1..n {
            res.set_coeff(i, 1, -1.)?;
            res.set_coeff(i, i + 1, 1.)?;
        }
        Ok(res)
    }
}
