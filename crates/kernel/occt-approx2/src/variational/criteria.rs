// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AppDef_LinearCriteria (ModelingData/TKGeomBase/AppDef/AppDef_LinearCriteria.cxx): the sum of the squared distances
//! of the points and of tension, flexion and jerk of a curve, each with its weight.

use std::cell::RefCell;
use std::rc::Rc;

use occt_approx::line_tool::MultiLine;

use super::fem::{AssemblyTable, Criterion, Curve, Kind};
use crate::error::{Error, Result};

/// Handle(FEmTool_Curve): two names of one curve see each other's changes, as in the C++.
pub type HCurve = Rc<RefCell<Curve>>;

#[derive(Clone, Debug)]
pub struct LinearCriteria {
    ssp: Rc<MultiLine>,
    /// Parameters of the points, from 0.
    parameters: Vec<f64>,
    /// What BuildCache computed for `cached`: the functions of the basis at the points `first..end`.
    cache: Vec<f64>,
    cached: Option<usize>,
    first: usize,
    end: usize,
    criteria: Vec<Criterion>,
    estimation: [f64; 3],
    quadratic_weight: f64,
    quality_weight: f64,
    percent: [f64; 3],
    point_weight: Vec<f64>,
    curve: Option<HCurve>,
    pub est_length: f64,
}

impl LinearCriteria {
    pub fn new(ssp: Rc<MultiLine>, nb_points: usize) -> Self {
        LinearCriteria {
            ssp,
            parameters: Vec::new(),
            cache: Vec::new(),
            cached: None,
            first: 0,
            end: 0,
            criteria: Vec::new(),
            estimation: [0.; 3],
            quadratic_weight: 0.,
            quality_weight: 0.,
            percent: [0.; 3],
            point_weight: vec![1.; nb_points],
            curve: None,
            est_length: 0.,
        }
    }

    pub fn set_parameters(&mut self, parameters: &[f64]) {
        self.parameters = parameters.to_vec();
        self.cached = None;
    }

    pub fn set_curve(&mut self, c: &HCurve) -> Result<()> {
        let (degree, order) = {
            let c = c.borrow();
            (c.work_degree(), c.base().niv_constr())
        };
        let of = |k: Kind| Criterion::new(k, degree, order);
        self.criteria = vec![of(Kind::Tension)?, of(Kind::Flexion)?, of(Kind::Jerk)?];
        self.curve = Some(c.clone());
        Ok(())
    }

    pub fn curve(&self) -> Result<&HCurve> {
        self.curve.as_ref().ok_or(Error::Domain("AppDef_LinearCriteria: no curve"))
    }

    pub fn set_estimation(&mut self, e: [f64; 3]) {
        self.estimation = e;
    }
    pub fn estimation(&self) -> [f64; 3] {
        self.estimation
    }

    /// AssemblyTable: for each dimension and element the global variables of the functions of the basis. Neighbours
    /// share those at the knot between them.
    pub fn assembly_table(&self) -> Result<AssemblyTable> {
        let c = self.curve()?.borrow();
        let (deg, at_knot) = (c.work_degree(), c.base().niv_constr() as usize + 1);
        let mut nb = 0;
        let mut table = Vec::with_capacity(c.dimension());
        let mut of_first = Vec::with_capacity(c.nb_elements());
        // The first variable at the knot where the element begins.
        let mut start = 1;
        for el in 0..c.nb_elements() {
            let mut index: Vec<usize> = (start..start + at_knot).collect();
            if el == 0 {
                nb += at_knot;
            }
            for _ in at_knot..2 * at_knot {
                nb += 1;
                index.push(nb + deg + 1 - 2 * at_knot);
            }
            for _ in 2 * at_knot..=deg {
                nb += 1;
                index.push(nb - at_knot);
            }
            start = nb - at_knot + 1;
            of_first.push(index);
        }
        for dim in 0..c.dimension() {
            table.push(of_first.iter().map(|t: &Vec<usize>| t.iter().map(|i| i + dim * nb).collect()).collect());
        }
        Ok(table)
    }

    /// QualityValues: the three criteria, and how much the estimations had to be changed (0, 1 or 2).
    pub fn quality_values(&mut self, j_min: [f64; 3]) -> Result<(i32, [f64; 3])> {
        let c = self.curve()?.borrow();
        let mut val = [0.; 3];
        for el in 0..c.nb_elements() {
            let coeffs = c.element(el);
            for (v, k) in val.iter_mut().zip(&self.criteria) {
                *v += k.value(&coeffs, c.dimension(), c.knots[el], c.knots[el + 1]);
            }
        }
        drop(c);
        let est = &mut self.estimation;
        let mut icdana = 0;
        for i in 0..3 {
            if val[i] < 0.8 * est[i] && est[i] > j_min[i] {
                if icdana < 1 {
                    icdana = 1;
                }
                if val[i] < 0.1 * est[i] {
                    icdana = 2;
                }
                est[i] = (1.05 * val[i]).max(j_min[i]);
            }
        }
        for (i, limit, add, far) in [(0, 2., 0.1, 10.), (1, 20., 0.1, 100.), (2, 20., 0.05, 100.)] {
            if val[i] > est[i] * limit {
                est[i] += val[i] * add;
                icdana = if icdana == 0 && !(val[i] > est[i] * far) { 1 } else { 2 };
            }
        }
        Ok((icdana, val))
    }

    /// ErrorValues: the largest distance, the sum of the squares of the distances and their sum.
    pub fn error_values(&self) -> Result<(f64, f64, f64)> {
        let mut c = self.curve()?.borrow_mut();
        let mut base = vec![0.; c.dimension()];
        let (mut max, mut quadratic, mut average) = (0f64, 0., 0.);
        for (i, &t) in self.parameters.iter().enumerate() {
            c.d0(t, &mut base);
            let mp = &self.point(i)?.mp;
            if base.len() != 3 * mp.p3.len() + 2 * mp.p2.len() {
                return Err(Error::Domain("AppDef_LinearCriteria::ErrorValues"));
            }
            let (of_3d, of_2d) = base.split_at(3 * mp.p3.len());
            let in_space = of_3d.chunks_exact(3).zip(&mp.p3).map(|(a, b)| square_distance(a, b));
            let in_plane = of_2d.chunks_exact(2).zip(&mp.p2).map(|(a, b)| square_distance(a, b));
            for square in in_space.chain(in_plane) {
                let dist = square.sqrt();
                max = max.max(dist);
                quadratic += square;
                average += dist;
            }
        }
        Ok((max, quadratic, average))
    }

    fn point(&self, i: usize) -> Result<&occt_approx::line_tool::MultiPointConstraint> {
        self.ssp.points.get(i).ok_or(Error::OutOfRange("AppDef_MultiLine::Value"))
    }

    /// Hessian(Element, Dimension, Dimension, H), the same for all dimensions: rows of WorkDegree + 1 numbers.
    pub fn hessian(&mut self, element: usize) -> Result<Vec<f64>> {
        let curve = self.curve()?.clone();
        let c = curve.borrow();
        let (deg, order) = (c.work_degree(), c.base().niv_constr() as usize);
        let n = deg + 1;
        let (first, last) = (c.knots[element], c.knots[element + 1]);
        let mut h = vec![0.; n * n];
        let mut aux = vec![0.; n * n];
        for (i, k) in self.criteria.iter().enumerate() {
            k.hessian(first, last, &mut aux, n);
            let f = self.quality_weight * self.percent[i] / self.estimation[i];
            h.iter_mut().zip(&aux).for_each(|(h, a)| *h += f * a);
        }
        aux.fill(0.);
        let coeff = (last - first) / 2.;
        let deg_h = 2 * order + 1;
        if self.cached != Some(element) {
            self.build_cache(element, &c)?;
        }
        let scale: Vec<f64> = (0..=deg_h).map(|i| coeff.powf((if i <= order { i } else { i - order - 1 }) as f64)).collect();
        for (bv, ipnt) in self.cache.chunks_exact(n).zip(self.first..self.end) {
            let poid = self.point_weight[ipnt] * 2.;
            for i in 0..=deg {
                let cur = if i <= deg_h { scale[i] * poid * bv[i] } else { bv[i] * poid };
                for j in i..=deg {
                    aux[i * n + j] += if j <= deg_h { cur * scale[j] * bv[j] } else { cur * bv[j] };
                }
            }
        }
        for i in 0..=deg {
            for j in i..=deg {
                h[i * n + j] += self.quadratic_weight * aux[i * n + j];
                h[j * n + i] = h[i * n + j];
            }
        }
        Ok(h)
    }

    pub fn gradient(&mut self, element: usize, dimension: usize) -> Result<Vec<f64>> {
        let curve = self.curve()?.clone();
        let c = curve.borrow();
        let (deg, order) = (c.work_degree(), c.base().niv_constr() as usize);
        if self.cached != Some(element) {
            self.build_cache(element, &c)?;
        }
        let mut g = vec![0.; deg + 1];
        for (bv, ipnt) in self.cache.chunks_exact(deg + 1).zip(self.first..self.end) {
            let mp = &self.point(ipnt)?.mp;
            let in_space = 3 * mp.p3.len();
            let coord = if dimension < in_space {
                mp.p3[dimension / 3][dimension % 3]
            } else {
                let k = dimension - in_space;
                mp.p2.get(k / 2).ok_or(Error::Domain("AppDef_LinearCriteria::Gradient"))?[k % 2]
            };
            let cur = coord * self.point_weight[ipnt];
            g.iter_mut().zip(bv).for_each(|(g, b)| *g += b * cur);
        }
        let f = 2. * self.quadratic_weight;
        g.iter_mut().for_each(|x| *x *= f);
        let coeff = (c.knots[element + 1] - c.knots[element]) / 2.;
        for i in 0..=2 * order + 1 {
            g[i] *= coeff.powf((if i <= order { i } else { i - order - 1 }) as f64);
        }
        Ok(g)
    }

    /// InputVector: the solution, from index 1, becomes the curve.
    pub fn input_vector(&mut self, x: &[f64], table: &AssemblyTable) -> Result<()> {
        let mut c = self.curve()?.borrow_mut();
        let deg = c.work_degree();
        for el in 0..c.nb_elements() {
            let coeffs: Vec<f64> = (0..=deg).flat_map(|i| table.iter().map(move |t| x[t[el][i]])).collect();
            c.set_degree(el, deg)?;
            c.set_element(el, &coeffs);
        }
        Ok(())
    }

    pub fn set_weight(&mut self, quadratic: f64, quality: f64, percent: [f64; 3]) -> Result<()> {
        if quadratic < 0. || quality < 0. || percent.iter().any(|&p| p < 0.) {
            return Err(Error::Domain("AppDef_LinearCriteria::SetWeight"));
        }
        self.quadratic_weight = quadratic;
        self.quality_weight = quality;
        let total = percent[0] + percent[1] + percent[2];
        self.percent = percent.map(|p| p / total);
        Ok(())
    }

    /// GetWeight: that of the distances and that of the quality.
    pub fn weight(&self) -> (f64, f64) {
        (self.quadratic_weight, self.quality_weight)
    }

    pub fn set_point_weight(&mut self, w: &[f64]) {
        self.point_weight = w.to_vec();
    }

    fn build_cache(&mut self, element: usize, c: &Curve) -> Result<()> {
        let (first, last) = (c.knots[element], c.knots[element + 1]);
        let mut from = None;
        for (i, &t) in self.parameters.iter().enumerate() {
            if (t > first && t <= last) || (element == 0 && t == first) {
                from.get_or_insert(i);
                self.end = i + 1;
            } else if t > last {
                break;
            }
        }
        self.cache.clear();
        self.first = from.unwrap_or(self.end);
        let base = c.base();
        let mut b = vec![0.; c.work_degree() + 1];
        for &t in &self.parameters[self.first..self.end] {
            let s = (t + -(last + first) / 2.) * (2. / (last - first));
            base.d0123(0, s, &mut b, &mut [], &mut [], &mut [])?;
            self.cache.extend_from_slice(&b);
        }
        self.cached = Some(element);
        Ok(())
    }
}

fn square_distance(a: &[f64], b: &[f64]) -> f64 {
    let mut sum = 0.;
    for (a, b) in a.iter().zip(b) {
        let d = a - b;
        sum += d * d;
    }
    sum
}
